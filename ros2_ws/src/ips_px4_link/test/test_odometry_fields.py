"""ips_px4_link.convert: FRD position -> VehicleOdometry field values."""

import math

from ips_px4_link.convert import POSE_FRAME_NED, VELOCITY_FRAME_NED, odometry_fields

# The full field list of px4_msgs/msg/VehicleOdometry.msg (MESSAGE_VERSION 0).
VEHICLE_ODOMETRY_FIELDS = {
    "timestamp", "timestamp_sample", "pose_frame", "position", "q", "velocity_frame",
    "velocity", "angular_velocity", "position_variance", "orientation_variance",
    "velocity_variance", "reset_counter", "quality",
}


def all_nan(values, n):
    return len(values) == n and all(math.isnan(v) for v in values)


def test_fills_every_field():
    assert set(odometry_fields((0.0, 0.0, 0.0), 0)) == VEHICLE_ODOMETRY_FIELDS


def test_worked_example():
    # 2 m forward, 3 m right, 1.5 m below the board origin: NED keeps the axes
    f = odometry_fields((2.0, 3.0, 1.5), 1_700_000_123_456)
    assert f["timestamp"] == f["timestamp_sample"] == 1_700_000_123_456
    assert f["pose_frame"] == POSE_FRAME_NED == 1
    assert f["position"] == [2.0, 3.0, 1.5]
    assert math.isnan(f["q"][0]) and f["q"][1:] == [0.0, 0.0, 0.0]
    assert f["velocity_frame"] == VELOCITY_FRAME_NED == 1
    for name in ("velocity", "angular_velocity", "position_variance",
                 "orientation_variance", "velocity_variance"):
        assert all_nan(f[name], 3), name
    assert f["reset_counter"] == 0 and f["quality"] == 0


def test_timestamp_is_int():
    f = odometry_fields((0.0, 0.0, 0.0), 12.9)
    assert f["timestamp"] == 12 and isinstance(f["timestamp"], int)


def test_arrays_are_independent():
    f = odometry_fields((0.0, 0.0, 0.0), 0)
    f["velocity"][0] = 1.0
    assert math.isnan(f["angular_velocity"][0])


def test_position_is_a_float_list_copy():
    f = odometry_fields((1, 2, 3), 0)
    assert f["position"] == [1.0, 2.0, 3.0]
    assert all(isinstance(c, float) for c in f["position"])
