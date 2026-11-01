"""ips_ros1_bridge.frames: relabelling RDF / FRU / FRD cube poses into FRD
(ported from the ros2 branch's ips_ros2_bridge/test/test_frames.py), and the
FRD -> ENU / base_link conversion for MAVROS. Pure Python, no ROS needed.
"""

import math

import pytest

from ips_ros1_bridge.frames import (
    frd_to_enu_quat,
    frd_to_enu_vec,
    normalize_label,
    quat_multiply,
    to_frd_quat,
    to_frd_vec,
)

S = math.sqrt(0.5)


def quat_to_matrix(q):
    """(x, y, z, w) -> 3x3 rotation as nested lists (row-major)."""
    x, y, z, w = q
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def column(m, j):
    return tuple(m[i][j] for i in range(3))


def body_down_in_world(label, q):
    """Third column of R: the body down axis (bottom face) expressed in the world."""
    return column(quat_to_matrix(to_frd_quat(label, q)), 2)


def close(a, b, tol=1e-12):
    return all(math.isclose(p, r, abs_tol=tol) for p, r in zip(a, b))


def same_rotation(a, b):
    """q and -q are the same rotation."""
    return close(a, b) or close(a, tuple(-c for c in b))


def yaw_pitch_roll(q):
    """ZYX Euler angles (yaw, pitch, roll) in degrees of an (x, y, z, w) quaternion."""
    x, y, z, w = q
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    return tuple(math.degrees(a) for a in (yaw, pitch, roll))


# --- relabelling into FRD (ported from the ros2 branch) ----------------------


def test_labels_normalise_and_default_to_rdf():
    assert normalize_label("FRD") == "FRD"
    assert normalize_label(" fru ") == "FRU"
    assert normalize_label("") == "RDF"
    assert normalize_label(None) == "RDF"


def test_unknown_label_is_an_error():
    with pytest.raises(ValueError):
        to_frd_vec("ENU", (0.0, 0.0, 0.0))
    with pytest.raises(ValueError):
        to_frd_quat("ned", (0.0, 0.0, 0.0, 1.0))


def test_frd_passes_through():
    assert to_frd_vec("FRD", (1.0, 2.0, 3.0)) == (1.0, 2.0, 3.0)
    assert to_frd_quat("FRD", (0.1, 0.2, 0.3, 0.9)) == (0.1, 0.2, 0.3, 0.9)


def test_fru_flips_the_vertical_axis():
    # x forward, y right, z up -> z down: only z changes sign
    assert to_frd_vec("FRU", (1.0, 2.0, 3.0)) == (1.0, 2.0, -3.0)
    # 1 m above the floor in FRU is -1 m down in FRD
    assert to_frd_vec("FRU", (0.0, 0.0, 1.0)) == (0.0, 0.0, -1.0)


def test_rdf_board_frame_to_frd():
    # board: x right, y down, z forward. FRD: forward = board -y, right = board +x, down = board +z
    assert to_frd_vec("RDF", (1.0, 0.0, 0.0)) == (0.0, 1.0, 0.0)  # board right -> FRD right
    assert to_frd_vec("RDF", (0.0, -1.0, 0.0)) == (1.0, 0.0, 0.0)  # board -y -> FRD forward
    assert to_frd_vec("RDF", (0.0, 0.0, 1.0)) == (0.0, 0.0, 1.0)  # board z -> FRD down


def test_cube_resting_flat_points_its_bottom_face_down_from_every_label():
    # FRD: identity orientation, bottom face along world down.
    assert close(body_down_in_world("FRD", (0.0, 0.0, 0.0, 1.0)), (0.0, 0.0, 1.0))
    # FRU: body z is the TOP face and world z is up, so a flat cube is also the
    # identity there; in FRD its bottom face must point down.
    assert close(body_down_in_world("FRU", (0.0, 0.0, 0.0, 1.0)), (0.0, 0.0, 1.0))
    # RDF: the same flat cube yawed 45 deg about the vertical; bottom still down.
    assert close(
        body_down_in_world("RDF", (0.0, 0.0, math.sin(math.pi / 8), math.cos(math.pi / 8))),
        (0.0, 0.0, 1.0),
    )
    # and a flat cube with any yaw in FRU still has its bottom face down in FRD
    assert close(body_down_in_world("FRU", (0.0, 0.0, S, S)), (0.0, 0.0, 1.0))


def test_fru_quaternion_reverses_the_sense_of_rotation():
    # A 90 deg roll about FRU x carries the right face to FRU up (+z). The same
    # physical roll in FRD carries it to FRD -z (up), so the FRD quaternion is
    # the roll with its sign reversed.
    m = quat_to_matrix(to_frd_quat("FRU", (S, 0.0, 0.0, S)))
    assert close(column(m, 1), (0.0, 0.0, -1.0))
    # A yaw is about the flipped axis itself, so it is unchanged: a 90 deg turn
    # carries forward to right in both conventions.
    m = quat_to_matrix(to_frd_quat("FRU", (0.0, 0.0, S, S)))
    assert close(column(m, 0), (0.0, 1.0, 0.0))


def test_rdf_quaternion_matches_c_r_ct():
    # 90 deg about board z (forward) carries board x (right) to board y (down).
    # Relabelled: board z is FRD down, board x is FRD right, board y is FRD
    # -forward. So in FRD the body right axis ends up at (-1, 0, 0).
    m = quat_to_matrix(to_frd_quat("RDF", (0.0, 0.0, S, S)))
    assert close(column(m, 1), (-1.0, 0.0, 0.0))


# --- FRD -> ENU / base_link (MAVROS) -----------------------------------------


def test_frd_position_maps_to_enu():
    # 1 m forward (north), 2 m right (east), 3 m below the origin
    assert frd_to_enu_vec((1.0, 2.0, 3.0)) == (2.0, 1.0, -3.0)


def test_level_cube_facing_forward_is_yaw_plus_90_in_enu():
    q = frd_to_enu_quat((0.0, 0.0, 0.0, 1.0))  # identity in FRD world / FRD body
    assert same_rotation(q, (0.0, 0.0, S, S))
    yaw, pitch, roll = yaw_pitch_roll(q if q[3] >= 0 else tuple(-c for c in q))
    assert (yaw, pitch, roll) == pytest.approx((90.0, 0.0, 0.0), abs=1e-9)
    m = quat_to_matrix(q)
    assert close(column(m, 0), (0.0, 1.0, 0.0))  # base_link x (forward) -> ENU +y (north)
    assert close(column(m, 1), (-1.0, 0.0, 0.0))  # base_link y (left) -> ENU -x (west)
    assert close(column(m, 2), (0.0, 0.0, 1.0))  # base_link z (up) -> ENU up


def test_enu_orientation_maps_body_axes_like_the_enu_position_map():
    # For any FRD orientation, rotating a base_link axis by q_enu must give the
    # ENU image of the matching FRD body axis rotated by q_frd:
    # base_link x = FRD x, base_link y = -FRD y, base_link z = -FRD z.
    q_frd = (0.1, -0.3, 0.5, 0.8)
    n = math.sqrt(sum(c * c for c in q_frd))
    q_frd = tuple(c / n for c in q_frd)
    m_frd = quat_to_matrix(q_frd)
    m_enu = quat_to_matrix(frd_to_enu_quat(q_frd))
    for j, sign in ((0, 1.0), (1, -1.0), (2, -1.0)):
        expected = frd_to_enu_vec(tuple(sign * c for c in column(m_frd, j)))
        assert close(column(m_enu, j), expected)


def test_mavros_chain_recovers_the_frd_quaternion():
    # MAVROS: q_ned_frd = NED_ENU_Q * q_enu_flu * AIRCRAFT_BASELINK_Q, with
    # NED_ENU_Q = rpy(pi, 0, pi/2) and AIRCRAFT_BASELINK_Q = rpy(pi, 0, 0).
    ned_enu_q = (S, S, 0.0, 0.0)
    aircraft_baselink_q = (1.0, 0.0, 0.0, 0.0)
    for q_frd in ((0.0, 0.0, 0.0, 1.0), (0.0, 0.0, S, S), (0.2, 0.1, -0.4, math.sqrt(1 - 0.21))):
        back = quat_multiply(quat_multiply(ned_enu_q, frd_to_enu_quat(q_frd)), aircraft_baselink_q)
        assert same_rotation(back, q_frd)


def test_fru_cube_above_the_origin_is_positive_up_in_enu():
    # The live server labels FRU: 0.3 m up is FRD z -0.3, ENU z +0.3.
    assert frd_to_enu_vec(to_frd_vec("FRU", (0.0, 0.0, 0.3))) == (0.0, 0.0, 0.3)
