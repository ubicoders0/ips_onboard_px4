"""Fixed rotation from the IPS world frame (RDF) to ENU.

The IPS world frame is RDF: +x right, +y down, +z forward (the camera-rig
convention of ws-ips). ENU is +x east, +y north, +z up. With "forward" taken as
east, the change of basis is

    p_enu = (z, -x, -y)

i.e. the proper rotation (det = +1)

    R_enu_rdf = [[ 0,  0,  1],
                 [-1,  0,  0],
                 [ 0, -1,  0]]

whose unit quaternion (x, y, z, w) is (-0.5, 0.5, -0.5, 0.5): 120 degrees about
(-1, 1, -1)/sqrt(3).

Positions and velocities are rotated as vectors. An orientation q that maps
cube-body vectors into the RDF world (world = R * body) becomes
q_enu = q_enu_rdf * q, which maps the same body vectors into ENU. The cube's own
body frame is left as IPS defines it; only the world frame changes.

Pure functions, no ROS or numpy dependency. Quaternions are (x, y, z, w) tuples.
"""

from typing import Tuple

Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]

# R_enu_rdf as a unit quaternion (x, y, z, w).
Q_ENU_FROM_RDF = (-0.5, 0.5, -0.5, 0.5)  # type: Quat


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


def rdf_to_enu_vector(v):
    # type: (Vec3) -> Vec3
    """Rotate a position or velocity from RDF to ENU: (x, y, z) -> (z, -x, -y)."""
    x, y, z = v
    return (z, -x, -y)


def rdf_to_enu_quaternion(q):
    # type: (Quat) -> Quat
    """Re-express a body->RDF-world orientation as body->ENU-world."""
    return quat_multiply(Q_ENU_FROM_RDF, q)
