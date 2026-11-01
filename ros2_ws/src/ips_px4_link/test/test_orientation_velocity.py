"""ips_px4_link.convert: quaternion reorder and velocity selection."""

import math

import pytest

from ips_px4_link.convert import (
    ORIENTATION_VARIANCE,
    VELOCITY_MAX_AGE_S,
    VELOCITY_VARIANCE,
    fresh_velocity,
    odometry_fields,
    px4_quaternion,
)

S = math.sqrt(0.5)  # 0.7071...


def all_nan(values, n):
    return len(values) == n and all(math.isnan(v) for v in values)


def assert_close(a, b, tol=1e-9):
    assert len(a) == len(b)
    assert all(abs(x - y) <= tol for x, y in zip(a, b)), (a, b)


# --- quaternion: bridge (x, y, z, w) -> PX4 [w, x, y, z] ---------------------

def test_identity():
    assert px4_quaternion((0.0, 0.0, 0.0, 1.0)) == [1.0, 0.0, 0.0, 0.0]


def test_yaw_plus_90():
    # +90 deg about z (down): nose turned to the right, i.e. facing east
    assert_close(px4_quaternion((0.0, 0.0, S, S)), [S, 0.0, 0.0, S])


def test_reorder_keeps_each_component():
    q = (0.1, 0.2, 0.3, 0.9)
    n = math.sqrt(sum(c * c for c in q))
    assert_close(px4_quaternion(q), [0.9 / n, 0.1 / n, 0.2 / n, 0.3 / n])


def test_normalises_a_scaled_input():
    q = px4_quaternion((0.0, 0.0, 2 * S, 2 * S))
    assert_close(q, [S, 0.0, 0.0, S])
    assert abs(math.fsum(c * c for c in q) - 1.0) < 1e-12


@pytest.mark.parametrize("bad", [
    (0.0, 0.0, 0.0, 0.0),
    (math.nan, 0.0, 0.0, 1.0),
    (0.0, math.inf, 0.0, 1.0),
    (0.0, 0.0, 0.0, -math.inf),
])
def test_rejects_unusable_quaternion(bad):
    assert px4_quaternion(bad) is None
    f = odometry_fields((0.0, 0.0, 0.0), 0, orientation_xyzw=bad)
    assert math.isnan(f["q"][0]) and f["q"][1:] == [0.0, 0.0, 0.0]
    assert all_nan(f["orientation_variance"], 3)


def test_odometry_with_orientation():
    f = odometry_fields((1.0, 2.0, -0.5), 0, orientation_xyzw=(0.0, 0.0, S, S))
    assert_close(f["q"], [S, 0.0, 0.0, S])
    assert f["orientation_variance"] == [ORIENTATION_VARIANCE] * 3
    assert f["position"] == [1.0, 2.0, -0.5]


def test_orientation_off_is_nan():
    # the node passes None when send_orientation is False
    f = odometry_fields((1.0, 2.0, -0.5), 0, orientation_xyzw=None)
    assert math.isnan(f["q"][0]) and f["q"][1:] == [0.0, 0.0, 0.0]
    assert all_nan(f["orientation_variance"], 3)


# --- velocity ----------------------------------------------------------------

V = (0.5, -0.25, 0.1)


def test_fresh_velocity_is_used():
    assert fresh_velocity(True, V, 0.05) == V
    assert fresh_velocity(True, V, 0.0) == V


def test_old_velocity_is_dropped():
    assert fresh_velocity(True, V, VELOCITY_MAX_AGE_S) is None
    assert fresh_velocity(True, V, 1.0) is None


def test_velocity_off_is_dropped():
    assert fresh_velocity(False, V, 0.01) is None


def test_no_velocity_sample_yet():
    assert fresh_velocity(True, None, None) is None
    assert fresh_velocity(True, V, None) is None


def test_negative_age_is_dropped():
    assert fresh_velocity(True, V, -0.1) is None


def test_odometry_with_velocity():
    f = odometry_fields((0.0, 0.0, 0.0), 0, velocity_frd=V)
    assert f["velocity"] == list(V)
    assert all(isinstance(c, float) for c in f["velocity"])
    assert f["velocity_variance"] == [VELOCITY_VARIANCE] * 3
    assert f["velocity_frame"] == 1
    assert all_nan(f["angular_velocity"], 3)


def test_odometry_without_velocity():
    f = odometry_fields((0.0, 0.0, 0.0), 0, velocity_frd=fresh_velocity(True, V, 0.5))
    assert all_nan(f["velocity"], 3)
    assert all_nan(f["velocity_variance"], 3)


def test_variance_arrays_are_independent():
    f = odometry_fields((0.0, 0.0, 0.0), 0, (0.0, 0.0, 0.0, 1.0), V)
    f["orientation_variance"][0] = 9.0
    f["velocity_variance"][0] = 9.0
    assert f["velocity_variance"][1] == VELOCITY_VARIANCE
    assert f["orientation_variance"][1] == ORIENTATION_VARIANCE
