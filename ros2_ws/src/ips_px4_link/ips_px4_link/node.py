"""The rclpy node ``ips_to_px4``: IPS cube pose -> PX4 visual odometry.

Subscribes to ``/ips/cube_<cube_id>/pose`` (geometry_msgs/PoseStamped from the
bridge, frame ``ips_frd``: FRD world, x forward, y right, z down; orientation
cube body FRD -> that world) and ``/ips/cube_<cube_id>/velocity``
(geometry_msgs/TwistStamped, linear part, same world). For each pose it
publishes one ``px4_msgs/VehicleOdometry`` on
``/fmu/in/vehicle_visual_odometry``, which the uXRCE-DDS agent forwards to PX4's
uORB topic ``vehicle_visual_odometry``. The fields are filled by
``convert.odometry_fields``: position and velocity unchanged as NED, the
quaternion reordered to (w, x, y, z). ``timestamp`` and ``timestamp_sample``
are this node's ROS time in microseconds at reception. The pose is the only
trigger; a velocity sample is attached to the next poses while it is newer
than ``convert.VELOCITY_MAX_AGE_S``.

Parameters (each defaults to an environment variable, else a fixed value):

- ``cube_id`` (int): which cube to forward. ``IPS_CUBE_ID``, else 0.
- ``send_orientation`` (bool): send ``q``; False keeps ``q[0]`` NaN.
  ``IPS_SEND_ORIENTATION`` (0 / 1), else True.
- ``send_velocity`` (bool): send the bridge's velocity; False keeps it NaN.
  ``IPS_SEND_VELOCITY`` (0 / 1), else False.

All topics use the sensor-data QoS (best effort, keep last 5), as PX4's
uXRCE-DDS topics do.
"""

import math
import os
import time

from geometry_msgs.msg import PoseStamped, TwistStamped
from px4_msgs.msg import VehicleOdometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from . import convert

NODE_NAME = "ips_to_px4"
PX4_TOPIC = "/fmu/in/vehicle_visual_odometry"
EXPECTED_FRAME = "ips_frd"  # the bridge's frame id for the derived cube pose
SUMMARY_PERIOD_S = 5.0
STALE_AFTER_S = 5.0
TRUE_WORDS = ("1", "true", "yes", "on")
FALSE_WORDS = ("0", "false", "no", "off")


def pose_topic(cube_id):
    return f"/ips/cube_{cube_id}/pose"


def velocity_topic(cube_id):
    return f"/ips/cube_{cube_id}/velocity"


def default_cube_id():
    """``IPS_CUBE_ID`` from the environment, else 0."""
    raw = os.environ.get("IPS_CUBE_ID", "").strip()
    return int(raw) if raw else 0


def env_flag(name, default):
    """Boolean environment variable (``0`` / ``1``, also false / true), else ``default``."""
    raw = os.environ.get(name, "").strip().lower()
    if not raw:
        return default
    if raw in TRUE_WORDS:
        return True
    if raw in FALSE_WORDS:
        return False
    raise ValueError(f"{name}={raw!r}: expected 0 or 1")


def _fmt(values):
    return "(" + ", ".join(f"{v:.3f}" for v in values) + ")"


class IpsToPx4Node(Node):
    def __init__(self, node_name=NODE_NAME):
        super().__init__(node_name)
        self._cube_id = self.declare_parameter("cube_id", default_cube_id()).value
        self._send_orientation = bool(
            self.declare_parameter("send_orientation", env_flag("IPS_SEND_ORIENTATION", True)).value
        )
        self._send_velocity = bool(
            self.declare_parameter("send_velocity", env_flag("IPS_SEND_VELOCITY", False)).value
        )
        self._in_topic = pose_topic(self._cube_id)
        self._vel_topic = velocity_topic(self._cube_id)
        self._pub = self.create_publisher(VehicleOdometry, PX4_TOPIC, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, self._in_topic, self._on_pose, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, self._vel_topic, self._on_velocity, qos_profile_sensor_data)
        self._count = 0  # poses forwarded in the current summary period
        self._with_velocity = 0  # of those, how many carried a velocity
        self._total = 0
        self._last_rx = None  # time.monotonic() of the last pose
        self._velocity = None  # (x, y, z) of the last velocity sample, FRD = NED
        self._velocity_rx = None  # time.monotonic() of its reception
        self._started = time.monotonic()
        self._frame_warned = False
        self._q_warned = False
        self.create_timer(SUMMARY_PERIOD_S, self._summary)
        self.get_logger().info(
            f"forwarding {self._in_topic} ({EXPECTED_FRAME}, FRD) -> {PX4_TOPIC} (NED); "
            f"orientation {'on' if self._send_orientation else 'off'}, "
            f"velocity {'on (' + self._vel_topic + ')' if self._send_velocity else 'off'}; "
            f"waiting for poses"
        )

    def _on_velocity(self, msg):
        lin = msg.twist.linear
        first = self._velocity is None
        self._velocity = (lin.x, lin.y, lin.z)
        self._velocity_rx = time.monotonic()
        if first:
            what = "forwarded as NED velocity" if self._send_velocity else "not forwarded (send_velocity false)"
            self.get_logger().info(
                f"first velocity on {self._vel_topic} [{msg.header.frame_id}]: "
                f"FRD {_fmt(self._velocity)} m/s, {what}"
            )

    def _on_pose(self, msg):
        p = msg.pose.position
        o = msg.pose.orientation
        q_xyzw = (o.x, o.y, o.z, o.w) if self._send_orientation else None
        age = time.monotonic() - self._velocity_rx if self._velocity_rx is not None else None
        velocity = convert.fresh_velocity(self._send_velocity, self._velocity, age)
        now_us = int(self.get_clock().now().nanoseconds / 1000)
        fields = convert.odometry_fields((p.x, p.y, p.z), now_us, q_xyzw, velocity)
        odom = VehicleOdometry()
        for name, value in fields.items():
            setattr(odom, name, value)
        self._pub.publish(odom)

        self._count += 1
        self._with_velocity += velocity is not None
        self._total += 1
        self._last_rx = time.monotonic()
        if self._total == 1:
            q = fields["q"]
            q_text = f"q (w, x, y, z) {_fmt(q)}" if not math.isnan(q[0]) else "no orientation"
            self.get_logger().info(
                f"first pose on {self._in_topic} [{msg.header.frame_id}]: "
                f"FRD {_fmt((p.x, p.y, p.z))} m, {q_text}, forwarded as NED"
            )
        if q_xyzw is not None and math.isnan(fields["q"][0]) and not self._q_warned:
            self._q_warned = True
            self.get_logger().warning(
                f"pose orientation {_fmt(q_xyzw)} is not a usable quaternion (norm 0 or not finite): "
                f"sending q[0] NaN for such poses"
            )
        if msg.header.frame_id != EXPECTED_FRAME and not self._frame_warned:
            self._frame_warned = True
            self.get_logger().warning(
                f"pose frame is {msg.header.frame_id!r}, expected {EXPECTED_FRAME!r}: "
                f"the bridge is not the version that publishes FRD, so the NED pose is wrong"
            )

    def _summary(self):
        count, self._count = self._count, 0
        with_velocity, self._with_velocity = self._with_velocity, 0
        if count:
            vel = f", {with_velocity} with velocity" if self._send_velocity else ""
            self.get_logger().info(
                f"last {SUMMARY_PERIOD_S:.0f} s: {count} poses -> {PX4_TOPIC}{vel} ({self._total} total)"
            )
            return
        since = self._last_rx if self._last_rx is not None else self._started
        idle = time.monotonic() - since
        if idle >= STALE_AFTER_S:
            what = "no pose yet" if self._last_rx is None else "no pose"
            # The timer already limits this to one line per period; the throttle
            # keeps it so if the period is ever shortened.
            self.get_logger().warning(
                f"last {idle:.0f} s: {what} on {self._in_topic} (bridge running? cube alive?)",
                throttle_duration_sec=STALE_AFTER_S,
            )
