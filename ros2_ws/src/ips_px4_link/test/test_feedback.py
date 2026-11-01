"""ips_px4_link.feedback: PX4 state -> CubePose in the server's frame.

The round-trip tests import the bridge's ``frames`` (pure Python). In the image
it is installed; from a plain checkout the sibling source folder is used.
"""

import math
import os
import random
import sys

import pytest

try:
    from ips_ros2_bridge import frames
except ImportError:  # plain `pytest` in ros2_ws/src/ips_px4_link
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "ips_ros2_bridge"))
    from ips_ros2_bridge import frames

from ips_px4_link.feedback import (
    CUBE_DETECTED_MAX_AGE_S,
    NO_CUBE_ID,
    DEFAULT_FRAME,
    DEFAULT_LEVER_ARM,
    DEFAULT_ZENOH_KEY,
    LABELS,
    check_key,
    cube_centre,
    cube_pose_fields,
    euler_xyz_deg,
    from_frd_quat,
    from_frd_vec,
    ips_quaternion,
    parse_lever_arm,
    rotation_matrix,
)

S = math.sqrt(0.5)
IDENTITY_WXYZ = (1.0, 0.0, 0.0, 0.0)

# FRD -> label as a matrix: v_label = M v_frd (inverse of frames.py's C).
M = {
    "FRD": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
    "FRU": [[1, 0, 0], [0, 1, 0], [0, 0, -1]],
    "RDF": [[0, 1, 0], [-1, 0, 0], [0, 0, 1]],
}


def close(a, b, tol=1e-12):
    return len(a) == len(b) and all(abs(x - y) <= tol for x, y in zip(a, b))


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def transpose(a):
    return [[a[j][i] for j in range(3)] for i in range(3)]


def random_unit_quat(rng):
    q = [rng.gauss(0.0, 1.0) for _ in range(4)]
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)


def axis_angle_xyzw(axis, deg):
    h = math.radians(deg) / 2
    return tuple(a * math.sin(h) for a in axis) + (math.cos(h),)


# --- defaults --------------------------------------------------------------

def test_defaults():
    assert DEFAULT_FRAME == "FRU"
    assert DEFAULT_LEVER_ARM == (0.0, 0.0, -0.20)
    assert NO_CUBE_ID == 4294967295  # -1 as uint32
    assert 0.0 < CUBE_DETECTED_MAX_AGE_S <= 1.0
    assert DEFAULT_ZENOH_KEY == "jon/fmc/ros2/zenoh/px4_cube_poses"


def test_key_check():
    assert check_key(" jon/fmc/ros2/zenoh/px4_cube_poses ") == DEFAULT_ZENOH_KEY
    for bad in ("", "a//b", "/a/b", "a/b/", "elcom/ws_ips/*/zenoh/x", "a/$*/b", "a/**"):
        with pytest.raises(ValueError):
            check_key(bad)


# --- the frame inverse -------------------------------------------------------

@pytest.mark.parametrize("label", LABELS)
def test_vector_round_trips_with_frames_py(label):
    rng = random.Random(1)
    for _ in range(50):
        v = tuple(rng.uniform(-5, 5) for _ in range(3))
        assert close(frames.to_frd_vec(label, from_frd_vec(label, v)), v)
        assert close(from_frd_vec(label, frames.to_frd_vec(label, v)), v)


@pytest.mark.parametrize("label", LABELS)
def test_quaternion_round_trips_with_frames_py(label):
    rng = random.Random(2)
    for _ in range(50):
        q = random_unit_quat(rng)
        assert close(frames.to_frd_quat(label, from_frd_quat(label, q)), q)
        assert close(from_frd_quat(label, frames.to_frd_quat(label, q)), q)


def test_fru_axis_table():
    # FRD x forward, y right, z down -> FRU x forward, y right, z up
    assert from_frd_vec("FRU", (1.0, 2.0, 3.0)) == (1.0, 2.0, -3.0)
    assert from_frd_vec("fru", (0.0, 0.0, -1.0)) == (0.0, 0.0, 1.0)  # 1 m above the floor


def test_rdf_axis_table():
    # board frame: x right, y down (toward the bottom row), z into the floor
    assert from_frd_vec("RDF", (1.0, 0.0, 0.0)) == (0.0, -1.0, 0.0)  # forward -> board -y
    assert from_frd_vec("RDF", (0.0, 1.0, 0.0)) == (1.0, 0.0, 0.0)  # right -> board +x
    assert from_frd_vec("RDF", (0.0, 0.0, 1.0)) == (0.0, 0.0, 1.0)  # down -> board +z
    assert from_frd_vec("", (1.0, 0.0, 0.0)) == (0.0, -1.0, 0.0)  # empty label = RDF


def test_unknown_label_is_an_error():
    with pytest.raises(ValueError):
        from_frd_vec("ENU", (0.0, 0.0, 0.0))
    with pytest.raises(ValueError):
        from_frd_quat("NED", (0.0, 0.0, 0.0, 1.0))


@pytest.mark.parametrize("label", LABELS)
def test_quaternion_is_the_conjugated_rotation(label):
    # ips_track publishes R_out = C R C^T; the quaternion must be that matrix.
    rng = random.Random(3)
    m = M[label]
    for _ in range(20):
        q = random_unit_quat(rng)
        expected = matmul(matmul(m, rotation_matrix(q)), transpose(m))
        got = rotation_matrix(from_frd_quat(label, q))
        assert all(close(got[i], expected[i], 1e-12) for i in range(3))


# --- quaternion reorder ------------------------------------------------------

def test_px4_quaternion_reorders_to_xyzw():
    assert ips_quaternion(IDENTITY_WXYZ) == (0.0, 0.0, 0.0, 1.0)
    assert close(ips_quaternion((S, 0.0, 0.0, S)), (0.0, 0.0, S, S))  # yaw +90 (nose right)
    q = (0.9, 0.1, 0.2, 0.3)
    n = math.sqrt(sum(c * c for c in q))
    assert close(ips_quaternion(q), (0.1 / n, 0.2 / n, 0.3 / n, 0.9 / n))


@pytest.mark.parametrize("bad", [(0.0, 0.0, 0.0, 0.0), (math.nan, 0.0, 0.0, 1.0), (1.0, math.inf, 0.0, 0.0)])
def test_unusable_quaternion(bad):
    assert ips_quaternion(bad) is None
    assert cube_pose_fields("FRU", (0.0, 0.0, 0.0), bad) is None


# --- lever arm -----------------------------------------------------------------

def test_level_drone_puts_the_cube_20_cm_above():
    q = (0.0, 0.0, 0.0, 1.0)
    assert close(cube_centre((1.0, 2.0, -1.0), q), (1.0, 2.0, -1.2))
    # a yaw does not move a vertical lever arm
    assert close(cube_centre((1.0, 2.0, -1.0), axis_angle_xyzw((0, 0, 1), 90)), (1.0, 2.0, -1.2))


def test_roll_right_90_moves_the_cube_to_the_right():
    # right side down: the drone's top faces east, so the cube is 0.2 m east of the FMU
    assert close(cube_centre((0.0, 0.0, -1.0), axis_angle_xyzw((1, 0, 0), 90)), (0.0, 0.2, -1.0))


def test_pitch_up_90_moves_the_cube_back():
    # nose up: the drone's top faces south (backward)
    assert close(cube_centre((0.0, 0.0, -1.0), axis_angle_xyzw((0, 1, 0), 90)), (-0.2, 0.0, -1.0))


def test_lever_arm_is_rotated_by_attitude():
    rng = random.Random(4)
    arm = (0.05, -0.03, -0.20)
    for _ in range(20):
        q = random_unit_quat(rng)
        r = rotation_matrix(q)
        expected = tuple(1.0 + sum(r[i][j] * arm[j] for j in range(3)) for i in range(3))
        assert close(cube_centre((1.0, 1.0, 1.0), q, arm), expected)


def test_parse_lever_arm():
    assert parse_lever_arm("0,0,-0.20") == (0.0, 0.0, -0.2)
    assert parse_lever_arm(" 0.1 , 0 ,-0.25") == (0.1, 0.0, -0.25)
    for bad in ("", "0,0", "0,0,0,0", "a,b,c", "0,0,nan"):
        with pytest.raises(ValueError):
            parse_lever_arm(bad)


# --- Euler (tracker convention R = Rx * Ry * Rz) -----------------------------

def test_euler_identity_and_single_axes():
    assert close(euler_xyz_deg(rotation_matrix((0.0, 0.0, 0.0, 1.0))), (0.0, 0.0, 0.0))
    assert close(euler_xyz_deg(rotation_matrix(axis_angle_xyzw((0, 0, 1), 30))), (0.0, 0.0, 30.0), 1e-9)
    assert close(euler_xyz_deg(rotation_matrix(axis_angle_xyzw((1, 0, 0), -20))), (-20.0, 0.0, 0.0), 1e-9)


# --- the whole pose ------------------------------------------------------------

def test_worked_example_fru():
    # FMU at N 1, E 2, 1 m up, level, nose to IPS forward; PX4 q identity.
    f = cube_pose_fields("FRU", (1.0, 2.0, -1.0), IDENTITY_WXYZ, velocity_ned=(0.5, 0.0, -0.1))
    assert close(f["position"], (1.0, 2.0, 1.2))  # cube centre 1.2 m up in FRU
    assert close(f["orientation"], (0.0, 0.0, 0.0, 1.0))
    assert close(f["rotation"], [1, 0, 0, 0, 1, 0, 0, 0, 1])
    assert close(f["euler_deg"], (0.0, 0.0, 0.0))
    assert close(f["velocity"], (0.5, 0.0, 0.1))  # climbing: FRU z positive


def test_yaw_right_90_in_fru():
    # PX4 yaw +90 (nose east): a yaw is about the flipped axis itself, so FRU keeps the numbers
    f = cube_pose_fields("FRU", (0.0, 0.0, 0.0), (S, 0.0, 0.0, S))
    assert close(f["orientation"], (0.0, 0.0, S, S))
    m = f["rotation"]
    # body forward (column 0) points to world right (FRU +y)
    assert close([m[0], m[3], m[6]], [0.0, 1.0, 0.0], 1e-12)
    assert close(f["euler_deg"], (0.0, 0.0, 90.0), 1e-9)


@pytest.mark.parametrize("label", LABELS)
def test_bridge_reads_back_what_px4_estimated(label):
    # The bridge's frames.py applied to what this node sends gives back the FRD cube pose.
    rng = random.Random(5)
    for _ in range(20):
        q_xyzw = random_unit_quat(rng)
        q_wxyz = (q_xyzw[3],) + q_xyzw[:3]
        p = tuple(rng.uniform(-3, 3) for _ in range(3))
        f = cube_pose_fields(label, p, q_wxyz)
        assert close(frames.to_frd_vec(label, f["position"]), cube_centre(p, q_xyzw), 1e-12)
        assert close(frames.to_frd_quat(label, f["orientation"]), q_xyzw, 1e-12)


def test_no_velocity_or_non_finite_velocity():
    assert cube_pose_fields("FRU", (0.0, 0.0, 0.0), IDENTITY_WXYZ)["velocity"] is None
    assert cube_pose_fields("FRU", (0.0, 0.0, 0.0), IDENTITY_WXYZ, velocity_ned=(math.nan, 0, 0))["velocity"] is None


def test_non_finite_position():
    assert cube_pose_fields("FRU", (math.nan, 0.0, 0.0), IDENTITY_WXYZ) is None
