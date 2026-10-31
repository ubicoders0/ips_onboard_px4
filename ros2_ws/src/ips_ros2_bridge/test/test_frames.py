"""ips_ros2_bridge.frames: the fixed IPS world (RDF) -> ENU rotation used by --enu."""

import math

from ips_ros2_bridge.frames import rdf_to_enu_quat, rdf_to_enu_vec


def test_rdf_to_enu_maps_vector():
    # right 1, down 2, forward 3 -> east/forward 3, north/left -1, up -2
    assert rdf_to_enu_vec((1.0, 2.0, 3.0)) == (3.0, -1.0, -2.0)


def test_rdf_to_enu_rotates_orientation():
    # 90 deg about RDF +y (down) turns body +x to RDF (0, 0, -1), i.e. backward,
    # which is ENU (-1, 0, 0). The ENU quaternion (0, s, -s, 0) maps body +x there.
    s = math.sqrt(0.5)
    q = rdf_to_enu_quat((0.0, s, 0.0, s))
    assert all(math.isclose(a, b, abs_tol=1e-12) for a, b in zip(q, (0.0, s, -s, 0.0)))
