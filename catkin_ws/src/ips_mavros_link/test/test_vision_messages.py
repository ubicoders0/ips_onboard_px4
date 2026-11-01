"""ips_mavros_link.convert and the node's settings: bridge ENU pose / velocity
-> MAVROS vision messages. Needs geometry_msgs, genpy and rospy (importable in
the image, with the catkin devel space sourced); no ROS master.

    python3 -m pytest -q -p no:cacheprovider /app/catkin_ws/src/ips_mavros_link/test
"""

import math
from io import BytesIO

import genpy
import pytest
from geometry_msgs.msg import PoseStamped, TwistStamped

from ips_mavros_link.convert import (
    EXPECTED_FRAME,
    MAVROS_FRAME,
    normalized_quaternion,
    vision_pose,
    vision_speed,
)
from ips_mavros_link.node import default_cube_id, default_send_velocity, parse_flag, pose_topic

STAMP = genpy.Time(1780951787, 15739653)  # stands in for rospy.Time.now() at reception


def bridge_pose(p, q, frame_id=EXPECTED_FRAME):
    msg = PoseStamped()
    msg.header.stamp = genpy.Time(42, 7)  # the IPS camera stamp: must not be passed on
    msg.header.frame_id = frame_id
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = p
    o = msg.pose.orientation
    o.x, o.y, o.z, o.w = q
    return msg


def test_pose_is_copied_with_map_frame_and_reception_stamp():
    s = math.sqrt(0.5)
    # cube 2 m east, 1 m north, 0.3 m up, level, base_link x north (yaw +90 deg)
    src = bridge_pose((2.0, 1.0, 0.3), (0.0, 0.0, s, s))
    out = vision_pose(src, STAMP)
    assert out is not src
    assert out.header.frame_id == MAVROS_FRAME == "map"
    assert out.header.stamp == STAMP
    p, o = out.pose.position, out.pose.orientation
    assert (p.x, p.y, p.z) == (2.0, 1.0, 0.3)
    assert (o.x, o.y, o.z, o.w) == pytest.approx((0.0, 0.0, s, s), abs=1e-15)
    assert src.header.frame_id == EXPECTED_FRAME and src.header.stamp == genpy.Time(42, 7)
    out.serialize(BytesIO())


def test_orientation_is_normalised():
    out = vision_pose(bridge_pose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 2.0)), STAMP)
    o = out.pose.orientation
    assert (o.x, o.y, o.z, o.w) == (0.0, 0.0, 0.0, 1.0)


def test_unusable_poses_are_rejected():
    assert vision_pose(bridge_pose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0)), STAMP) is None
    assert vision_pose(bridge_pose((0.0, 0.0, 0.0), (math.nan, 0.0, 0.0, 1.0)), STAMP) is None
    assert vision_pose(bridge_pose((math.inf, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)), STAMP) is None
    assert normalized_quaternion((0.0, 0.0, 0.0, 0.0)) is None


def test_velocity_keeps_linear_enu_and_zero_angular():
    src = TwistStamped()
    src.header.frame_id = EXPECTED_FRAME
    src.twist.linear.x, src.twist.linear.y, src.twist.linear.z = 0.1, -0.2, 0.3
    src.twist.angular.z = 9.0
    out = vision_speed(src, STAMP)
    assert out.header.frame_id == "map" and out.header.stamp == STAMP
    assert (out.twist.linear.x, out.twist.linear.y, out.twist.linear.z) == (0.1, -0.2, 0.3)
    assert (out.twist.angular.x, out.twist.angular.y, out.twist.angular.z) == (0.0, 0.0, 0.0)
    src.twist.linear.y = math.nan
    assert vision_speed(src, STAMP) is None


def test_settings_default_from_the_environment(monkeypatch):
    monkeypatch.delenv("IPS_CUBE_ID", raising=False)
    monkeypatch.delenv("IPS_SEND_VELOCITY", raising=False)
    assert default_cube_id() == 0 and default_send_velocity() is False
    monkeypatch.setenv("IPS_CUBE_ID", " 3 ")
    monkeypatch.setenv("IPS_SEND_VELOCITY", "1")
    assert default_cube_id() == 3 and default_send_velocity() is True
    assert pose_topic(3) == "/ips/cube_3/pose"


def test_flags_accept_roslaunch_and_env_spellings():
    # roslaunch types value="1" as int, value="true" as bool; env values are strings
    for value, expected in ((True, True), (0, False), (1, True), ("0", False), ("TRUE", True), (" off ", False)):
        assert parse_flag(value, "x") is expected
    with pytest.raises(ValueError):
        parse_flag("2", "x")
    with pytest.raises(ValueError):
        parse_flag(2, "x")
