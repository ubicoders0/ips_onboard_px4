"""PX4's fused state -> one CubePose in the IPS server's axis convention.

Pure Python (no rclpy, no px4_msgs, no protobuf), so the mapping is unit-tested
without ROS; ``feedback_node`` copies the returned values into a
``custom.CubePoses_pb2.CubePose`` and publishes it over Zenoh.

Input, from PX4 over uXRCE-DDS:

- ``vehicle_local_position``: the FMU's position (x, y, z) in NED, metres, and
  its velocity (vx, vy, vz) in NED, m/s. While PX4 fuses the IPS (fusion cases
  1 and 3) NED is the bridge's ``ips_frd`` world by construction: north = IPS
  forward (board -y), east = IPS right (board +x), down = board +z.
- ``vehicle_attitude``: ``q`` (w, x, y, z), the Hamiltonian rotation body FRD
  -> NED. The cube is mounted front face to the nose and bottom face down, so
  the cube body is the drone's FRD body and ``q`` is also the cube orientation.

Lever arm. PX4 fuses the IPS cube centre with ``EKF2_EV_POS_X/Y/Z``, the cube
centre relative to the FMU in body FRD (default here as on PX4: 0, 0, -0.20,
20 cm above). The point sent back is the cube centre again, comparable one to
one with the IPS's own cube:

    p_cube = p_fmu + R(q) * lever_arm            (NED = ips_frd, FRD world)

Frame. ips_track publishes in the convention its ``output_frame.yaml`` names in
``CubePoses.frame`` (``FRU`` on the server at the time of writing). The bridge's
``frames.to_frd_*`` maps each label into FRD; this module applies the exact
inverse, FRD -> label, so the pose lands where the server and Rerun expect it:

    label   position, velocity (FRD -> label)   quaternion (x, y, z, w)
    FRD     unchanged                           unchanged
    FRU     (x, y, -z)                          (-x, -y, z, w)
    RDF     (y, -x, z)                          (y, -x, z, w)

FRU is FRD with the vertical axis flipped, D = diag(1, 1, -1), its own inverse;
D is a reflection, so the quaternion maps its axis through D and reverses the
angle. RDF (the board frame) is ``p_frd = C p_rdf`` with C = Rz(+90 deg), so
``p_rdf = C^T p_frd`` and the quaternion's vector part goes through C^T.

The rotation matrix (row-major, body -> world) and the XYZ Euler angles
(``R = Rx * Ry * Rz``, degrees, the tracker's ``mat_to_euler_xyz_deg``) are
computed from the relabelled quaternion, as ips_track fills them.

Quaternions are (x, y, z, w) tuples unless named ``_wxyz``; vectors (x, y, z).
"""

import math

FRD = "FRD"
FRU = "FRU"
RDF = "RDF"
LABELS = (FRD, FRU, RDF)
DEFAULT_FRAME = FRU  # ips_track's output_frame.yaml on the IPS server
DEFAULT_LEVER_ARM = (0.0, 0.0, -0.20)  # EKF2_EV_POS_X/Y/Z of the boot profile
# cube_id while the IPS does not detect the cube: -1, which the proto's uint32
# field carries as 4294967295 (the server's own ids are 0-based and small).
NO_CUBE_ID = 0xFFFFFFFF
# The cube counts as detected while its last bridge pose (published only for
# alive cubes) is newer than this, seconds since reception.
CUBE_DETECTED_MAX_AGE_S = 0.5
# An attitude older than this (seconds since reception) is not used: PX4
# streams vehicle_attitude much faster, so a fresh one is milliseconds old.
ATTITUDE_MAX_AGE_S = 0.2

# The Zenoh key, a plain sb-style 5-chunk topic name
# (<device>/<workspace>/<module>/<transport>/<topic>), and the wire tag every sb
# zenoh publisher stamps on a CubePoses sample.
DEFAULT_ZENOH_KEY = "jon/fmc/ros2/zenoh/px4_cube_poses"
WIRE_TAG = "application/protobuf;ros2/custom/CubePoses"


def check_key(key):
    """``key`` stripped, if it is a concrete Zenoh key (no wildcard, no empty chunk); else ValueError."""
    k = str(key).strip()
    chunks = k.split("/")
    if not k or not all(chunks) or any(ch in k for ch in "*$?#"):
        raise ValueError(f"zenoh key {key!r}: expected a concrete key such as {DEFAULT_ZENOH_KEY}")
    return k


def normalize_label(label):
    """``" fru "`` -> ``"FRU"``; empty or None -> ``"RDF"`` (as frames.py). Raises ValueError otherwise."""
    name = (label or RDF).strip().upper()
    if name not in LABELS:
        raise ValueError(f"unknown frame {label!r}; expected one of {', '.join(LABELS)}")
    return name


def from_frd_vec(label, v):
    """Position or velocity (x, y, z) in FRD -> the ``label`` convention (inverse of frames.to_frd_vec)."""
    x, y, z = v
    name = normalize_label(label)
    if name == FRD:
        return (x, y, z)
    if name == FRU:
        return (x, y, -z)
    return (y, -x, z)  # RDF: C^T


def from_frd_quat(label, q):
    """Orientation body -> world (x, y, z, w) in FRD -> ``label`` (inverse of frames.to_frd_quat)."""
    x, y, z, w = q
    name = normalize_label(label)
    if name == FRD:
        return (x, y, z, w)
    if name == FRU:
        return (-x, -y, z, w)  # reflection, its own inverse
    return (y, -x, z, w)  # RDF: axis through C^T


def ips_quaternion(q_wxyz):
    """PX4 ``q`` [w, x, y, z] -> (x, y, z, w), normalised. None if the norm is 0 or not finite."""
    w, x, y, z = (float(c) for c in q_wxyz)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if not math.isfinite(n) or n == 0.0:
        return None
    return (x / n, y / n, z / n, w / n)


def rotation_matrix(q):
    """Unit quaternion (x, y, z, w) -> 3x3 rotation, nested lists, row-major."""
    x, y, z, w = q
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def rotate(q, v):
    """``R(q) * v`` for a unit quaternion (x, y, z, w)."""
    m = rotation_matrix(q)
    return tuple(sum(m[i][j] * v[j] for j in range(3)) for i in range(3))


def cube_centre(position_ned, q, lever_arm=DEFAULT_LEVER_ARM):
    """FMU position (NED) + lever arm (body FRD) rotated by ``q`` (x, y, z, w) -> cube centre (NED)."""
    d = rotate(q, lever_arm)
    return tuple(float(p) + d[i] for i, p in enumerate(position_ned))


def euler_xyz_deg(m):
    """XYZ Euler degrees of a row-major R (``R = Rx * Ry * Rz``), as ips_track's mat_to_euler_xyz_deg."""
    sy = max(-1.0, min(1.0, m[0][2]))
    ry = math.asin(sy)
    cy = math.sqrt(1.0 - sy * sy)
    if cy > 1e-6:
        rx, rz = math.atan2(-m[1][2], m[2][2]), math.atan2(-m[0][1], m[0][0])
    elif sy > 0.0:
        rx, rz = math.atan2(m[1][0], m[1][1]), 0.0
    else:
        rx, rz = math.atan2(-m[1][0], m[1][1]), 0.0
    return (math.degrees(rx), math.degrees(ry), math.degrees(rz))


def parse_lever_arm(text):
    """``"0, 0, -0.20"`` -> (0.0, 0.0, -0.2). Raises ValueError unless three finite numbers."""
    parts = [p for p in str(text).replace(",", " ").split() if p]
    values = tuple(float(p) for p in parts)
    if len(values) != 3 or not all(math.isfinite(v) for v in values):
        raise ValueError(f"lever arm {text!r}: expected three numbers x, y, z (body FRD, metres)")
    return values


def cube_pose_fields(label, position_ned, q_wxyz, lever_arm=DEFAULT_LEVER_ARM, velocity_ned=None):
    """CubePose pose field name -> value, in the ``label`` convention, for one PX4 state.

    ``position_ned`` the FMU position (m), ``q_wxyz`` PX4's attitude, ``lever_arm``
    the cube centre relative to the FMU in body FRD (m), ``velocity_ned`` the FMU
    velocity (m/s) or None. Returns None when the quaternion is unusable or the
    position is not finite (the node then sends ``alive`` false).

    ``velocity`` is the FMU's velocity relabelled, without the lever-arm term
    ``omega x lever_arm`` (no angular rate is read).
    """
    q = ips_quaternion(q_wxyz)
    if q is None or not all(math.isfinite(float(c)) for c in position_ned):
        return None
    centre = cube_centre(position_ned, q, lever_arm)
    q_out = from_frd_quat(label, q)
    m = rotation_matrix(q_out)
    velocity = None
    if velocity_ned is not None and all(math.isfinite(float(c)) for c in velocity_ned):
        velocity = from_frd_vec(label, tuple(float(c) for c in velocity_ned))
    return {
        "position": from_frd_vec(label, centre),
        "orientation": q_out,
        "rotation": [m[i][j] for i in range(3) for j in range(3)],
        "euler_deg": euler_xyz_deg(m),
        "velocity": velocity,
    }
