"""The rospy node ``ips_to_mavros``: IPS cube pose -> MAVROS vision pose.

Subscribes to ``/ips/cube_<cube_id>/pose`` (geometry_msgs/PoseStamped from
``ips_ros1_bridge --enu``, frame ``ips_enu``: ENU world, base_link cube body)
and, for each pose, publishes one geometry_msgs/PoseStamped on
``/mavros/vision_pose/pose`` with ``header.frame_id`` ``map`` and
``header.stamp`` this node's ROS time at reception (``convert.vision_pose``).
MAVROS converts it to NED / FRD and sends VISION_POSITION_ESTIMATE to PX4.

With ``send_velocity`` it also republishes ``/ips/cube_<cube_id>/velocity``
(geometry_msgs/TwistStamped, ENU, only published by the bridge when the IPS
tracker runs its ``kf`` filter) on ``/mavros/vision_speed/speed_twist``, frame
``map``, stamped at reception (``convert.vision_speed``). Stock
``px4_config.yaml`` makes MAVROS listen on ``speed_twist_cov`` instead;
``launch/mavros.launch`` sets ``vision_speed/twist_cov`` false so that it
listens on ``speed_twist``.

A pose or velocity whose frame id is not ``ips_enu`` is not forwarded (a
bridge without ``--enu`` publishes FRD in ``ips_frd``, which MAVROS would read
as ENU: wrong axes), and neither is one with a non-finite position or an
unusable quaternion. Both are warned about once and counted in the summary.

Parameters (each defaults to an environment variable, else a fixed value):

- ``~cube_id`` (int): which cube to forward. ``IPS_CUBE_ID``, else 0.
- ``~send_velocity`` (bool; also 0 / 1 or true / false as a string): forward
  the velocity too. ``IPS_SEND_VELOCITY`` (0 / 1), else false.

Log: the settings at start, the first pose received, one summary every 5 s
(poses forwarded, subscribers on /mavros/vision_pose/pose: 0 means MAVROS is
not running), and a warning every 5 s while no pose arrives.
"""

import os
import sys
import threading
import time
from typing import Any, List, Optional, Set

import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped

from .convert import EXPECTED_FRAME, vision_pose, vision_speed

NODE_NAME = "ips_to_mavros"
VISION_POSE_TOPIC = "/mavros/vision_pose/pose"
VISION_SPEED_TOPIC = "/mavros/vision_speed/speed_twist"
SUMMARY_PERIOD_S = 5.0
STALE_AFTER_S = 5.0
TRUE_WORDS = ("1", "true", "yes", "on")
FALSE_WORDS = ("0", "false", "no", "off")


def pose_topic(cube_id):
    # type: (int) -> str
    return "/ips/cube_%d/pose" % cube_id


def velocity_topic(cube_id):
    # type: (int) -> str
    return "/ips/cube_%d/velocity" % cube_id


def default_cube_id():
    # type: () -> int
    """``IPS_CUBE_ID`` from the environment, else 0."""
    raw = os.environ.get("IPS_CUBE_ID", "").strip()
    return int(raw) if raw else 0


def parse_flag(value, name):
    # type: (Any, str) -> bool
    """A boolean parameter or environment value: bool, 0 / 1, or a word.

    roslaunch types ``value="1"`` as int and ``value="true"`` as bool, an
    environment variable is a string; all of them are accepted.
    """
    if isinstance(value, bool):
        return value
    if isinstance(value, int) and value in (0, 1):
        return bool(value)
    raw = str(value).strip().lower()
    if raw in TRUE_WORDS:
        return True
    if raw in FALSE_WORDS:
        return False
    raise ValueError("%s=%r: expected 0 or 1 (or false / true)" % (name, value))


def default_send_velocity():
    # type: () -> bool
    """``IPS_SEND_VELOCITY`` (0 / 1) from the environment, else False."""
    raw = os.environ.get("IPS_SEND_VELOCITY", "").strip()
    return parse_flag(raw, "IPS_SEND_VELOCITY") if raw else False


def _fmt(values):
    # type: (Any) -> str
    return "(" + ", ".join("%.3f" % v for v in values) + ")"


class IpsToMavros(object):
    """Subscriptions, publishers and counters of one ``ips_to_mavros`` node."""

    def __init__(self, cube_id, send_velocity):
        # type: (int, bool) -> None
        self._cube_id = cube_id
        self._send_velocity = send_velocity
        self._in_topic = pose_topic(cube_id)
        self._vel_topic = velocity_topic(cube_id)
        self._lock = threading.Lock()  # subscriber and timer callbacks run on their own threads
        self._count = 0  # poses forwarded in the current summary period
        self._vel_count = 0  # velocities forwarded in the current summary period
        self._rejected = 0  # poses / velocities not forwarded in the current period
        self._total = 0
        self._vel_total = 0
        self._last_rx = None  # type: Optional[float]  # time.monotonic() of the last pose
        self._started = time.monotonic()
        self._warned = set()  # type: Set[str]

        # queue_size=1 in: only the newest pose matters; tcp_nodelay: no Nagle delay.
        self._pose_pub = rospy.Publisher(VISION_POSE_TOPIC, PoseStamped, queue_size=10)
        rospy.Subscriber(self._in_topic, PoseStamped, self._on_pose, queue_size=1, tcp_nodelay=True)
        self._speed_pub = None  # type: Any
        if send_velocity:
            self._speed_pub = rospy.Publisher(VISION_SPEED_TOPIC, TwistStamped, queue_size=10)
            rospy.Subscriber(
                self._vel_topic, TwistStamped, self._on_velocity, queue_size=1, tcp_nodelay=True
            )
        rospy.Timer(rospy.Duration(SUMMARY_PERIOD_S), self._summary)
        rospy.loginfo(
            "cube %d: forwarding %s (expects frame %s, ENU) -> %s (frame map); "
            "velocity %s; waiting for poses",
            cube_id,
            self._in_topic,
            EXPECTED_FRAME,
            VISION_POSE_TOPIC,
            "on (%s -> %s)" % (self._vel_topic, VISION_SPEED_TOPIC) if send_velocity else "off",
        )

    def _warn_once(self, tag, text):
        # type: (str, str) -> None
        if tag not in self._warned:
            self._warned.add(tag)
            rospy.logwarn(text)

    def _frame_ok(self, msg, what):
        # type: (Any, str) -> bool
        frame_id = msg.header.frame_id
        if frame_id == EXPECTED_FRAME:
            return True
        self._warn_once(
            "frame " + what,
            "%s frame is %r, expected %r: not forwarding it (start the bridge with --enu; "
            "launch/onboard.launch does)" % (what, frame_id, EXPECTED_FRAME),
        )
        return False

    def _on_pose(self, msg):
        # type: (Any) -> None
        now = rospy.Time.now()
        out = vision_pose(msg, now) if self._frame_ok(msg, "pose") else None
        if out is None:
            if msg.header.frame_id == EXPECTED_FRAME:
                o = msg.pose.orientation
                self._warn_once(
                    "pose value",
                    "pose %s / %s is not usable (non-finite position or quaternion norm 0): "
                    "not forwarding such poses"
                    % (_fmt((msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)),
                       _fmt((o.x, o.y, o.z, o.w))),
                )
            with self._lock:
                self._rejected += 1
            return
        self._pose_pub.publish(out)
        with self._lock:
            self._count += 1
            self._total += 1
            self._last_rx = time.monotonic()
            first = self._total == 1
        if first:
            p, o = out.pose.position, out.pose.orientation
            rospy.loginfo(
                "first pose on %s [%s]: ENU %s m, q (x, y, z, w) %s -> %s [map]",
                self._in_topic,
                msg.header.frame_id,
                _fmt((p.x, p.y, p.z)),
                _fmt((o.x, o.y, o.z, o.w)),
                VISION_POSE_TOPIC,
            )

    def _on_velocity(self, msg):
        # type: (Any) -> None
        now = rospy.Time.now()
        out = vision_speed(msg, now) if self._frame_ok(msg, "velocity") else None
        if out is None:
            with self._lock:
                self._rejected += 1
            return
        self._speed_pub.publish(out)
        with self._lock:
            self._vel_count += 1
            self._vel_total += 1
            first = self._vel_total == 1
        if first:
            v = out.twist.linear
            rospy.loginfo(
                "first velocity on %s: ENU %s m/s -> %s [map]",
                self._vel_topic,
                _fmt((v.x, v.y, v.z)),
                VISION_SPEED_TOPIC,
            )

    def _summary(self, _event=None):
        # type: (Any) -> None
        with self._lock:
            count, self._count = self._count, 0
            vel_count, self._vel_count = self._vel_count, 0
            rejected, self._rejected = self._rejected, 0
            total, last_rx = self._total, self._last_rx
        if count:
            parts = ["%d poses -> %s" % (count, VISION_POSE_TOPIC)]
            if self._send_velocity:
                parts.append("%d velocities -> %s" % (vel_count, VISION_SPEED_TOPIC))
            if rejected:
                parts.append("%d not forwarded" % rejected)
            # 0 subscribers: MAVROS is not running (or not on this master).
            rospy.loginfo(
                "last %.0fs: %s (%d total; %d subscribers on %s)",
                SUMMARY_PERIOD_S, ", ".join(parts), total,
                self._pose_pub.get_num_connections(), VISION_POSE_TOPIC,
            )
            return
        idle = time.monotonic() - (last_rx if last_rx is not None else self._started)
        if rejected:
            rospy.logwarn(
                "last %.0fs: %d poses / velocities on %s not forwarded (see the warning above)",
                SUMMARY_PERIOD_S, rejected, self._in_topic,
            )
        elif idle >= STALE_AFTER_S:
            what = "no pose yet" if last_rx is None else "no pose for %.0f s" % idle
            rospy.logwarn(
                "%s on %s (bridge running? cube alive? IPS_CUBE_ID?)", what, self._in_topic
            )


def main(argv=None):
    # type: (Optional[List[str]]) -> int
    """``rosrun ips_mavros_link ips_to_mavros [_cube_id:=N] [_send_velocity:=true]``."""
    rospy.init_node(NODE_NAME, argv=argv)  # installs rospy's SIGINT/SIGTERM handlers
    try:
        cube_id = int(rospy.get_param("~cube_id", default_cube_id()))
        send_velocity = parse_flag(
            rospy.get_param("~send_velocity", default_send_velocity()), "~send_velocity"
        )
    except ValueError as exc:
        rospy.logfatal("bad setting: %s", exc)
        return 2
    IpsToMavros(cube_id, send_velocity)
    rospy.spin()
    return 0


if __name__ == "__main__":
    sys.exit(main())
