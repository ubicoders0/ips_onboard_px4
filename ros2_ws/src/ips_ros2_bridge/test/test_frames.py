"""ips_ros2_bridge.frames: relabelling RDF / FRU / FRD cube poses into FRD."""

import math

import pytest

from ips_ros2_bridge.frames import normalize_label, to_frd_quat, to_frd_vec


def quat_to_matrix(q):
    """(x, y, z, w) -> 3x3 rotation as nested lists (row-major)."""
    x, y, z, w = q
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def body_down_in_world(label, q):
    """Third column of R: the body down axis (bottom face) expressed in the world."""
    m = quat_to_matrix(to_frd_quat(label, q))
    return tuple(m[i][2] for i in range(3))


def close(a, b):
    return all(math.isclose(p, r, abs_tol=1e-12) for p, r in zip(a, b))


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
    s = math.sqrt(0.5)
    # FRD: identity orientation, bottom face along world down.
    assert close(body_down_in_world("FRD", (0.0, 0.0, 0.0, 1.0)), (0.0, 0.0, 1.0))
    # FRU: body z is the TOP face and world z is up, so a flat cube is also the
    # identity there; in FRD its bottom face must point down.
    assert close(body_down_in_world("FRU", (0.0, 0.0, 0.0, 1.0)), (0.0, 0.0, 1.0))
    # RDF: the same flat cube yawed 45 deg about the vertical; bottom still down.
    assert close(body_down_in_world("RDF", (0.0, 0.0, math.sin(math.pi / 8), math.cos(math.pi / 8))),
                 (0.0, 0.0, 1.0))
    # and a flat cube with any yaw in FRU still has its bottom face down in FRD
    assert close(body_down_in_world("FRU", (0.0, 0.0, s, s)), (0.0, 0.0, 1.0))


def test_fru_quaternion_reverses_the_sense_of_rotation():
    # A 90 deg roll about FRU x carries the right face to FRU up (+z). The same
    # physical roll in FRD carries it to FRD -z (up), so the FRD quaternion is
    # the roll with its sign reversed.
    s = math.sqrt(0.5)
    m = quat_to_matrix(to_frd_quat("FRU", (s, 0.0, 0.0, s)))
    right_in_world = tuple(m[i][1] for i in range(3))
    assert close(right_in_world, (0.0, 0.0, -1.0))
    # A yaw is about the flipped axis itself, so it is unchanged: a 90 deg turn
    # carries forward to right in both conventions.
    m = quat_to_matrix(to_frd_quat("FRU", (0.0, 0.0, s, s)))
    forward_in_world = tuple(m[i][0] for i in range(3))
    assert close(forward_in_world, (0.0, 1.0, 0.0))


def test_rdf_quaternion_matches_c_r_ct():
    # 90 deg about board z (forward) carries board x (right) to board y (down).
    # Relabelled: board z is FRD down, board x is FRD right, board y is FRD
    # -forward. So in FRD the body right axis ends up at (-1, 0, 0).
    s = math.sqrt(0.5)
    m = quat_to_matrix(to_frd_quat("RDF", (0.0, 0.0, s, s)))
    right_in_world = tuple(m[i][1] for i in range(3))
    assert close(right_in_world, (-1.0, 0.0, 0.0))
