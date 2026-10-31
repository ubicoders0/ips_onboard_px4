"""Fixed rotation from the IPS world frame (RDF) to ENU, for ``--enu``.

The IPS world frame is RDF: +x right, +y down, +z forward (metres), the frame
of the sbNN_full.yaml camera extrinsics. The ENU frame used here takes the IPS
forward axis as east: +x east/forward, +y north/left, +z up. So

    p_enu = (z, -x, -y)    for p_rdf = (x, y, z)

which is the proper rotation (det +1)

    R_enu_rdf = [[ 0,  0,  1],
                 [-1,  0,  0],
                 [ 0, -1,  0]]

with quaternion Q_ENU_FROM_RDF = (x, y, z, w) = (-0.5, 0.5, -0.5, 0.5).

Orientations rotate the same way: a cube orientation q (body -> RDF world)
becomes q_enu = Q_ENU_FROM_RDF * q (body -> ENU world). The body frame is left
as defined in CubePoses.proto (+X right face, +Y back face, +Z bottom face);
only the world frame changes. Velocities are vectors and use rdf_to_enu_vec.

Quaternions are (x, y, z, w) tuples, vectors (x, y, z) tuples.
"""

Q_ENU_FROM_RDF = (-0.5, 0.5, -0.5, 0.5)


def rdf_to_enu_vec(v):
    """RDF world vector (x, y, z) -> ENU (z, -x, -y)."""
    x, y, z = v
    return (z, -x, -y)


def quat_mul(a, b):
    """Hamilton product a * b of (x, y, z, w) quaternions (apply b, then a)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def rdf_to_enu_quat(q):
    """Orientation body -> RDF world as (x, y, z, w) -> body -> ENU world."""
    return quat_mul(Q_ENU_FROM_RDF, q)
