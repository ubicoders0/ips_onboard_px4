"""The rclpy node ``px4_to_ips``: PX4's fused pose -> the IPS server, as a cube.

Subscribes to PX4's ``vehicle_local_position`` (FMU position and velocity, NED)
and ``vehicle_attitude`` (``q`` body FRD -> NED) on ``/fmu/out``. Their DDS
names carry PX4's ``_v<N>`` suffix for a ``MESSAGE_VERSION`` above 0, so the
local position arrives on ``/fmu/out/vehicle_local_position_v1``. For each
local position sample it publishes one ``custom/CubePoses`` protobuf (the type
ips_track publishes for its own cubes) holding one cube, ``cube_id``, over
Zenoh on ``zenoh_key`` (default ``jon/fmc/ros2/zenoh/px4_cube_poses``), tagged
``application/protobuf;ros2/custom/CubePoses`` like every sb publisher.

The pose is the cube centre (lever arm applied) relabelled from FRD into
``frame`` (see ``feedback``). ``alive`` is false in two cases: while PX4 does
not mark x, y and z valid or no attitude newer than
``feedback.ATTITUDE_MAX_AGE_S`` has arrived (pose fields unset), and while the
IPS does not detect the cube (``cube_id`` -1; the pose fields stay filled,
PX4's estimate is still valid, consumers that follow the proto ignore it).
Nothing is published while no local position arrives (FMU not connected).

Parameters (each defaults to an environment variable, else a fixed value):

- ``cube_id`` (int): the IPS cube this estimate belongs to, the same cube
  ``ips_to_px4`` forwards to PX4: ``IPS_CUBE_ID``, else 0. The message carries
  that id while the IPS detects the cube (a pose on ``/ips/cube_<cube_id>/pose``
  newer than ``feedback.CUBE_DETECTED_MAX_AGE_S``; the bridge publishes it only
  for alive cubes) and ``feedback.NO_CUBE_ID`` (-1 as the proto's uint32,
  4294967295) while it does not. The Zenoh key, not the id, says the pose is
  PX4's. The key must stay outside what the bridge subscribes to
  (``<device>/ws_ips/*/zenoh/*``), or the bridge would republish it as
  ``/ips/cube_<cube_id>/pose`` and feed PX4 its own estimate as vision.
- ``frame`` (str): ``FRU``, ``FRD`` or ``RDF``, the convention of the server's
  ``output_frame.yaml``. ``IPS_PX4_FRAME``, else ``FRU``.
- ``lever_arm`` (double[3]): cube centre relative to the FMU, body FRD, m.
  ``IPS_PX4_LEVER_ARM`` (``x,y,z``), else ``0,0,-0.20`` (EKF2_EV_POS_X/Y/Z).
- ``zenoh_key`` (str): ``IPS_PX4_ZENOH_KEY``, else
  ``jon/fmc/ros2/zenoh/px4_cube_poses``.

The Zenoh session is the bridge's (``ips_ros2_bridge.zenoh_io``): peer with
multicast scouting, or a client of ``ZENOH_CONNECT``. The PX4 topics use the
sensor-data QoS (best effort, keep last 5).
"""

import os
import sys
import time

import rclpy
import zenoh
from custom.CubePoses_pb2 import CubePoses
from geometry_msgs.msg import PoseStamped
from ips_ros2_bridge import zenoh_io
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from . import feedback

NODE_NAME = "px4_to_ips"
SUMMARY_PERIOD_S = 5.0
STALE_AFTER_S = 5.0


def px4_topic(name, msg_cls):
    """``/fmu/out/<name>``, plus ``_v<N>`` when the message's MESSAGE_VERSION is N > 0 (as PX4 names it)."""
    version = int(getattr(msg_cls, "MESSAGE_VERSION", 0))
    return f"/fmu/out/{name}" + (f"_v{version}" if version else "")


LOCAL_POSITION_TOPIC = px4_topic("vehicle_local_position", VehicleLocalPosition)
ATTITUDE_TOPIC = px4_topic("vehicle_attitude", VehicleAttitude)


def env_int(name, default):
    raw = os.environ.get(name, "").strip()
    return int(raw) if raw else default


def env_str(name, default):
    return os.environ.get(name, "").strip() or default


def default_lever_arm():
    raw = os.environ.get("IPS_PX4_LEVER_ARM", "").strip()
    return list(feedback.parse_lever_arm(raw) if raw else feedback.DEFAULT_LEVER_ARM)


def _fmt(values):
    return "(" + ", ".join(f"{v:.3f}" for v in values) + ")"


class Px4ToIpsNode(Node):
    def __init__(self, session, node_name=NODE_NAME):
        super().__init__(node_name)
        self._cube_id = int(self.declare_parameter("cube_id", env_int("IPS_CUBE_ID", 0)).value)
        self._frame = feedback.normalize_label(self.declare_parameter(
            "frame", env_str("IPS_PX4_FRAME", feedback.DEFAULT_FRAME)).value)
        lever = self.declare_parameter("lever_arm", default_lever_arm()).value
        self._lever_arm = feedback.parse_lever_arm(",".join(str(v) for v in lever))
        self._key = feedback.check_key(self.declare_parameter(
            "zenoh_key", env_str("IPS_PX4_ZENOH_KEY", feedback.DEFAULT_ZENOH_KEY)).value)
        self._cube_topic = f"/ips/cube_{self._cube_id}/pose"

        self._pub = session.declare_publisher(self._key, encoding=feedback.WIRE_TAG)
        self._q = None  # last attitude, PX4 order (w, x, y, z)
        self._q_rx = None  # time.monotonic() of its reception
        self._cube_rx = None  # time.monotonic() of the last IPS pose of the cube (detected)
        self._seq = 0
        self._last_alive = (0, 0)  # (sec, nanosec) of the last alive message
        self._sent = 0  # messages in the current summary period
        self._alive = 0  # of those, how many with alive true
        self._detected_count = 0  # of those, how many carried the IPS cube id (cube detected)
        self._total = 0
        self._last_lpos_rx = None
        self._started = time.monotonic()

        self.create_subscription(VehicleLocalPosition, LOCAL_POSITION_TOPIC, self._on_local_position,
                                 qos_profile_sensor_data)
        self.create_subscription(VehicleAttitude, ATTITUDE_TOPIC, self._on_attitude, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, self._cube_topic, self._on_cube_pose, qos_profile_sensor_data)
        self.create_timer(SUMMARY_PERIOD_S, self._summary)
        self.get_logger().info(
            f"publishing PX4's pose ({LOCAL_POSITION_TOPIC} + {ATTITUDE_TOPIC}) as cube {self._cube_id} "
            f"while the IPS detects it ({self._cube_topic}), else cube {feedback.NO_CUBE_ID} (-1), "
            f"in {self._frame} on zenoh {self._key} [{feedback.WIRE_TAG}]; "
            f"lever arm (body FRD) {_fmt(self._lever_arm)} m; waiting for PX4"
        )

    def close(self):
        self._pub.undeclare()

    def _on_cube_pose(self, msg):
        first = self._cube_rx is None
        self._cube_rx = time.monotonic()
        if first:
            self.get_logger().info(f"first IPS pose on {self._cube_topic}: cube {self._cube_id} detected")

    def _detected(self, now):
        """True while the IPS detects the cube: its last pose is newer than CUBE_DETECTED_MAX_AGE_S."""
        return self._cube_rx is not None and now - self._cube_rx < feedback.CUBE_DETECTED_MAX_AGE_S

    def _on_attitude(self, msg):
        first = self._q is None
        self._q = tuple(float(c) for c in msg.q)
        self._q_rx = time.monotonic()
        if first:
            self.get_logger().info(f"first attitude on {ATTITUDE_TOPIC}: q (w, x, y, z) {_fmt(self._q)}")

    def _on_local_position(self, msg):
        self._last_lpos_rx = time.monotonic()
        fresh_q = (self._q if self._q_rx is not None
                   and self._last_lpos_rx - self._q_rx < feedback.ATTITUDE_MAX_AGE_S else None)
        fields = None
        if msg.xy_valid and msg.z_valid and fresh_q is not None:
            velocity = (msg.vx, msg.vy, msg.vz) if msg.v_xy_valid and msg.v_z_valid else None
            fields = feedback.cube_pose_fields(self._frame, (msg.x, msg.y, msg.z), fresh_q,
                                               self._lever_arm, velocity)

        now_ns = self.get_clock().now().nanoseconds  # ROS time = the Jetson's wall clock
        stamp = (int(now_ns // 1_000_000_000), int(now_ns % 1_000_000_000))
        self._seq += 1
        detected = self._detected(self._last_lpos_rx)
        cube_id = self._cube_id if detected else feedback.NO_CUBE_ID
        alive = fields is not None and detected
        out = CubePoses(stamp_sec=stamp[0], stamp_nanosec=stamp[1], frame_seq=self._seq, frame=self._frame)
        cube = out.cubes.add(cube_id=cube_id, alive=alive)
        if alive:
            self._last_alive = stamp
        if fields is not None:
            cube.position.x, cube.position.y, cube.position.z = fields["position"]
            cube.rotation.m.extend(fields["rotation"])
            cube.euler_deg.x, cube.euler_deg.y, cube.euler_deg.z = fields["euler_deg"]
            o = cube.orientation
            o.x, o.y, o.z, o.w = fields["orientation"]
            if fields["velocity"] is not None:
                cube.velocity.x, cube.velocity.y, cube.velocity.z = fields["velocity"]
        cube.last_seen_sec, cube.last_seen_nanosec = self._last_alive
        self._pub.put(out.SerializeToString())

        self._sent += 1
        self._alive += alive
        self._detected_count += detected
        self._total += 1
        if self._total == 1:
            if alive:
                what = (f"cube {cube_id} alive at {self._frame} {_fmt(fields['position'])} m, "
                        f"q (x, y, z, w) {_fmt(fields['orientation'])}")
            elif fields is not None:
                what = (f"cube {cube_id} (-1) alive false (IPS not detecting cube {self._cube_id}), "
                        f"PX4 at {self._frame} {_fmt(fields['position'])} m")
            elif not (msg.xy_valid and msg.z_valid):
                what = f"cube {cube_id} alive false (PX4 xy_valid {msg.xy_valid}, z_valid {msg.z_valid})"
            elif fresh_q is None:
                what = f"cube {cube_id} alive false (no attitude in the last {feedback.ATTITUDE_MAX_AGE_S} s)"
            else:
                what = f"cube {cube_id} alive false (attitude or position not finite)"
            self.get_logger().info(
                f"first local position on {LOCAL_POSITION_TOPIC}: FMU NED {_fmt((msg.x, msg.y, msg.z))} m; "
                f"sent on {self._key}: {what}"
            )

    def _summary(self):
        sent, self._sent = self._sent, 0
        alive, self._alive = self._alive, 0
        detected, self._detected_count = self._detected_count, 0
        if sent:
            self.get_logger().info(
                f"last {SUMMARY_PERIOD_S:.0f} s: {sent} CubePoses -> {self._key} "
                f"({alive} alive, {detected} as cube {self._cube_id}, {sent - detected} as cube -1 "
                f"(IPS not detecting it), {self._frame}; {self._total} total)"
            )
            return
        since = self._last_lpos_rx if self._last_lpos_rx is not None else self._started
        idle = time.monotonic() - since
        if idle >= STALE_AFTER_S:
            what = "no local position yet" if self._last_lpos_rx is None else "no local position"
            # The timer already limits this to one line per period; the throttle
            # keeps it so if the period is ever shortened.
            self.get_logger().warning(
                f"last {idle:.0f} s: {what} on {LOCAL_POSITION_TOPIC} (FMU connected? agent session?)",
                throttle_duration_sec=STALE_AFTER_S,
            )


def main(argv=None):
    """``ros2 run ips_px4_link px4_to_ips``: open Zenoh, spin the node, close both on SIGINT / SIGTERM."""
    argv = sys.argv if argv is None else argv
    rclpy.init(args=argv)
    session = node = None
    status = 0
    try:
        session = zenoh_io.open_session(zenoh_io.endpoints_from_env())
        node = Px4ToIpsNode(session)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ValueError, zenoh.ZError) as e:
        print(f"{NODE_NAME}: error: {e}", file=sys.stderr)
        status = 1
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if session is not None:
            session.close()
        rclpy.try_shutdown()
        print(f"{NODE_NAME} stopped", file=sys.stderr)
    return status


if __name__ == "__main__":
    sys.exit(main())
