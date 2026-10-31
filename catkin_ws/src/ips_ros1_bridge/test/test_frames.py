"""Critical RDF -> ENU cases (policy: .claude/skills/minimal-tests). Pure Python."""

import pytest

from ips_ros1_bridge.frames import quat_multiply, rdf_to_enu_quaternion, rdf_to_enu_vector


def test_rdf_vector_maps_to_enu_as_z_minus_x_minus_y():
    assert rdf_to_enu_vector((1.0, 2.0, 3.0)) == (3.0, -1.0, -2.0)


def test_enu_orientation_rotates_body_axes_like_the_enu_position_map():
    # 90 deg about RDF +y: body +x -> world (0, 0, -1), body +z -> world (1, 0, 0).
    # Re-expressed in ENU via (z, -x, -y) those are (-1, 0, 0) and (0, -1, 0).
    h = 0.5 ** 0.5
    q_enu = rdf_to_enu_quaternion((0.0, h, 0.0, h))

    def rotate(q, v):
        x, y, z, _ = quat_multiply(quat_multiply(q, (v[0], v[1], v[2], 0.0)), (-q[0], -q[1], -q[2], q[3]))
        return (x, y, z)

    assert rotate(q_enu, (1.0, 0.0, 0.0)) == pytest.approx((-1.0, 0.0, 0.0), abs=1e-12)
    assert rotate(q_enu, (0.0, 0.0, 1.0)) == pytest.approx((0.0, -1.0, 0.0), abs=1e-12)
