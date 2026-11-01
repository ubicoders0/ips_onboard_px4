"""Cube pose frames: relabel from ``CubePoses.frame`` into FRD, then FRD -> ENU.

Step 1, relabel into FRD (the ros2 branch's ``ips_ros2_bridge.frames``, ported)
------------------------------------------------------------------------------

ips_track names the axis convention of every CubePoses message in its ``frame``
field (``output_frame.yaml``): ``RDF``, ``FRD`` or ``FRU``. All three are
relabellings of the same board frame, so converting between them is an exact
axis permutation with signs, no calibration involved. ips_track applies the
same relabelling to the world and to the cube body, so the stored rotation is
``R' = C R C^T`` and ``world = R' * body + t'`` holds in the named frame.

Target: FRD, PX4's convention. World: x forward (board -y), y right (board +x),
z down (board +z). Body: x out the front face, y out the right face, z out the
bottom face.

    RDF  board frame, x right, y down, z forward (the proto's default)
         p_frd = (-y, x, z)           C = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
    FRU  x forward, y right, z up: FRD with the vertical axis flipped
         p_frd = (x, y, -z)           C = diag(1, 1, -1)
    FRD  no change

A quaternion changes under ``C R C^T`` by mapping its vector part through C,
and negating it when C is a reflection (FRU, det -1), which reverses the sense
of rotation. An empty label means RDF (a publisher that predates the field).
Anything else is an error (``normalize_label`` raises ValueError).

Step 2, FRD -> ENU for MAVROS (``--enu``)
-----------------------------------------

MAVROS's ``/mavros/vision_pose/pose`` takes a pose in ROS conventions (REP 103):
world ENU (x east, y north, z up) and body ``base_link`` (x forward, y left,
z up). MAVROS converts it itself before it sends VISION_POSITION_ESTIMATE:

    p_ned        = R_NED_ENU * p_enu
    q_ned_frd    = Q_NED_ENU * q_enu_flu * Q_FLU_FRD
                   (ftf::transform_orientation_enu_ned(
                        ftf::transform_orientation_baselink_aircraft(q)))

The bridge's FRD world is NED by convention (north := the IPS forward axis,
board -y; ips_to_px4 on the ros2 branch makes the same choice), and its body
frame is already PX4's FRD body. So the ENU output is the inverse of MAVROS's
chain:

    p_enu        = R_ENU_NED * p_frd = (y, x, -z)
    q_enu_flu    = Q_ENU_FROM_FRD * q_frd * Q_FRD_FROM_FLU

with

    R_ENU_NED    = [[0, 1, 0], [1, 0, 0], [0, 0, -1]]
                   180 deg about (1, 1, 0)/sqrt(2): q = (s, s, 0, 0), s = sqrt(1/2)
    R_FRD_FLU    = diag(1, -1, -1)
                   180 deg about x: q = (1, 0, 0, 0)

Both are half turns, so each is its own inverse (up to the quaternion sign):
``Q_ENU_FROM_FRD`` is MAVROS's NED_ENU_Q and ``Q_FRD_FROM_FLU`` its
AIRCRAFT_BASELINK_Q. Feeding ``q_enu_flu`` back through MAVROS's chain returns
``q_frd`` exactly.

Worked example: a level cube facing the IPS forward axis is the identity in
FRD/FRD. In ENU/base_link it is ``(s, s, 0, 0) * (1, 0, 0, 0) = (0, 0, -s, -s)``,
i.e. ``(0, 0, s, s)``: yaw +90 deg about ENU z, no roll or pitch, base_link x
pointing along ENU +y (north = IPS forward). Position (1, 2, 3) FRD (1 m
forward, 2 m right, 3 m below the origin) is (2, 1, -3) ENU. Velocities map
like positions.

Pure functions, no ROS or numpy dependency. Quaternions are (x, y, z, w)
tuples, vectors (x, y, z) tuples.
"""

import math
from typing import Optional, Tuple

Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]

FRD = "FRD"
FRU = "FRU"
RDF = "RDF"
LABELS = (FRD, FRU, RDF)
DEFAULT_LABEL = RDF  # CubePoses.frame of a publisher that predates the field

_S = math.sqrt(0.5)
# R_ENU_NED (= R_ENU_FRD-world): 180 deg about (1, 1, 0)/sqrt(2). MAVROS's NED_ENU_Q.
Q_ENU_FROM_FRD = (_S, _S, 0.0, 0.0)  # type: Quat
# R_FRD_FLU (base_link -> FRD body): 180 deg about x. MAVROS's AIRCRAFT_BASELINK_Q.
Q_FRD_FROM_FLU = (1.0, 0.0, 0.0, 0.0)  # type: Quat


def normalize_label(label):
    # type: (Optional[str]) -> str
    """``" frd "`` -> ``"FRD"``; empty or None -> ``"RDF"``. Raises ValueError otherwise."""
    name = (label or DEFAULT_LABEL).strip().upper()
    if name not in LABELS:
        raise ValueError(
            "unknown CubePoses.frame %r; expected one of %s" % (label, ", ".join(LABELS))
        )
    return name


def to_frd_vec(label, v):
    # type: (Optional[str], Vec3) -> Vec3
    """Position or velocity (x, y, z) in the ``label`` convention -> FRD."""
    x, y, z = v
    name = normalize_label(label)
    if name == FRD:
        return (x, y, z)
    if name == FRU:
        return (x, y, -z)
    return (-y, x, z)  # RDF


def to_frd_quat(label, q):
    # type: (Optional[str], Quat) -> Quat
    """Orientation body -> world, (x, y, z, w), in the ``label`` convention -> FRD."""
    x, y, z, w = q
    name = normalize_label(label)
    if name == FRD:
        return (x, y, z, w)
    if name == FRU:
        return (-x, -y, z, w)  # reflection: axis through C, angle negated
    return (-y, x, z, w)  # RDF: proper rotation, axis through C


def quat_multiply(a, b):
    # type: (Quat, Quat) -> Quat
    """Hamilton product a * b of two (x, y, z, w) quaternions."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def frd_to_enu_vec(v):
    # type: (Vec3) -> Vec3
    """Position or velocity in the FRD (= NED) world -> ENU: (x, y, z) -> (y, x, -z)."""
    x, y, z = v
    return (y, x, -z)


def frd_to_enu_quat(q):
    # type: (Quat) -> Quat
    """FRD body -> FRD world  ->  base_link (FLU) body -> ENU world, as MAVROS expects.

    ``Q_ENU_FROM_FRD * q * Q_FRD_FROM_FLU``; see the module docstring.
    """
    return quat_multiply(quat_multiply(Q_ENU_FROM_FRD, q), Q_FRD_FROM_FLU)
