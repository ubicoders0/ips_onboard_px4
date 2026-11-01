"""The rclpy node: drain queued Zenoh samples, publish them as ROS 2 topics.

Zenoh delivers samples on its own threads; ``enqueue`` only appends them to a
bounded deque and a 200 Hz timer drains it on the executor thread, so every
rclpy publisher is used from one thread.

Outputs (publishers are created on first sight of a topic or cube):

- raw mirror of every ws_ips topic: ``/ips/<topic>`` for a singleton module,
  ``/ips/<topic>/<instance>`` for an instanced one (``/ips/cube_poses``,
  ``/ips/markers/sb00``), typed by the sample's wire tag (``ips_msgs`` for the
  custom messages); values are copied unchanged, in the axis convention the
  publisher names in ``CubePoses.frame`` (``RDF``, the board frame, when the
  field is empty);
- from CubePoses only, per alive cube ``<id>``: ``/ips/cube_<id>/pose``
  (geometry_msgs/PoseStamped), ``/ips/cube_<id>/velocity``
  (geometry_msgs/TwistStamped, linear only, when the tracker sets a velocity)
  and the tf ``ips_frd`` -> ``cube_<id>``. These are always FRD (PX4's
  convention, world and body): each message is relabelled from the convention
  its ``frame`` field names (RDF, FRU or FRD, see ``frames``). The label is
  logged whenever it changes; a message with an unknown label gets no derived
  output and a warning.

All bridge topics use the sensor-data QoS (best effort, keep last 5).
"""

import collections
import re
from dataclasses import dataclass

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster

from . import convert, frames
from .zenoh_io import parse_key

TOPIC_PREFIX = "/ips"
FRAME_FRD = "ips_frd"  # frame id of the derived pose, velocity and tf
DRAIN_HZ = 200.0
SUMMARY_PERIOD_S = 5.0
INBOX_LEN = 512  # oldest samples are dropped if the executor falls behind
CUBE_POSES = (convert.CUSTOM_PKG, "CubePoses")


def ros_token(s):
    """Make ``s`` a valid ROS 2 name token (alphanumerics and ``_``, no leading digit)."""
    t = re.sub(r"[^A-Za-z0-9_]", "_", s)
    return t if t and not t[0].isdigit() else "_" + t


def ros_topic(tk):
    """``/ips/<topic>`` or, for an instanced module, ``/ips/<topic>/<instance>``."""
    topic = f"{TOPIC_PREFIX}/{ros_token(tk.topic)}"
    return f"{topic}/{ros_token(tk.instance)}" if tk.instance else topic


def ros_type_name(ros_cls):
    return f"{ros_cls.__module__.split('.')[0]}/msg/{ros_cls.__name__}"


@dataclass
class _Route:
    pb_cls: type
    ros_cls: type
    topic: str
    pub: object
    cube_poses: bool


@dataclass
class _CubePubs:
    pose: object
    velocity: object = None


class BridgeNode(Node):
    def __init__(self, node_name, key_expr):
        super().__init__(node_name)
        self._key_expr = key_expr
        self._inbox = collections.deque(maxlen=INBOX_LEN)
        self._types = {}  # wire tag -> (pb_cls, ros_cls), or None when unusable
        self._routes = {}  # (zenoh key, wire tag) -> _Route, or None when skipped
        self._pubs = {}  # (ROS topic, ROS class) -> publisher
        self._cubes = {}  # cube id -> _CubePubs
        self._cube_frame = None  # CubePoses.frame of the last frame seen, as sent
        self._counts = collections.Counter()
        self._tf = TransformBroadcaster(self)
        self.create_timer(1.0 / DRAIN_HZ, self._drain)
        self.create_timer(SUMMARY_PERIOD_S, self._summary)

    def enqueue(self, key, tag, payload):
        """Zenoh-thread entry point: hand one sample to the executor thread."""
        self._inbox.append((key, tag, payload))

    def _drain(self):
        for _ in range(len(self._inbox)):
            # A SIGINT/SIGTERM can invalidate the context between two frames of
            # this timer; publishing then raises RCLError, so stop draining.
            if not self.context.ok():
                return
            try:
                key, tag, payload = self._inbox.popleft()
            except IndexError:
                return
            self._handle(key, tag, payload)

    def _handle(self, key, tag, payload):
        if (key, tag) not in self._routes:
            self._routes[(key, tag)] = self._make_route(key, tag)
        route = self._routes[(key, tag)]
        if route is None:
            self._counts["skipped"] += 1
            return
        try:
            pb = route.pb_cls.FromString(payload)
            ros = convert.proto_to_ros(pb, route.ros_cls)
        except Exception as e:  # one bad frame must not stop the bridge
            self._counts["errors"] += 1
            self.get_logger().warning(
                f"cannot convert a sample on {key}: {e}", throttle_duration_sec=SUMMARY_PERIOD_S
            )
            return
        route.pub.publish(ros)
        self._counts[route.topic] += 1
        if route.cube_poses:
            self._publish_cubes(pb)

    def _make_route(self, key, tag):
        tk = parse_key(key)
        if tk is None:
            self.get_logger().warning(f"skipping {key}: not a 5-segment sb key")
            return None
        if tag not in self._types:
            try:
                self._types[tag] = convert.resolve_types(tag)
            except LookupError as e:
                self.get_logger().warning(f"skipping samples tagged {tag!r}: {e}")
                self._types[tag] = None
        if self._types[tag] is None:
            return None
        pb_cls, ros_cls = self._types[tag]
        topic = ros_topic(tk)
        pub = self._pubs.get((topic, ros_cls))
        if pub is None:
            pub = self.create_publisher(ros_cls, topic, qos_profile_sensor_data)
            self._pubs[(topic, ros_cls)] = pub
        self.get_logger().info(f"new topic {key} [{tag}] -> {topic} ({ros_type_name(ros_cls)})")
        return _Route(pb_cls, ros_cls, topic, pub, convert.parse_wire_tag(tag) == CUBE_POSES)

    def _cube_pubs(self, cube_id):
        pubs = self._cubes.get(cube_id)
        if pubs is None:
            base = f"{TOPIC_PREFIX}/cube_{cube_id}"
            pubs = _CubePubs(self.create_publisher(PoseStamped, f"{base}/pose", qos_profile_sensor_data))
            self._cubes[cube_id] = pubs
            self.get_logger().info(f"new cube {cube_id} -> {base}/pose, tf {FRAME_FRD} -> cube_{cube_id}")
        return pubs

    def _cube_label(self, frame):
        """Validated ``CubePoses.frame`` of one message, or None (logged) if unknown.

        Logs the label when it is first seen or changes.
        """
        if frame.frame != self._cube_frame:
            self._cube_frame = frame.frame
            try:
                label = frames.normalize_label(frame.frame)
            except ValueError as e:
                self.get_logger().warning(f"{e}: no derived cube outputs until it is one of them")
            else:
                self.get_logger().info(
                    f"cube poses arrive as {label} (CubePoses.frame {frame.frame!r}); "
                    f"derived outputs in {FRAME_FRD}"
                )
        try:
            return frames.normalize_label(frame.frame)
        except ValueError:
            self._counts["unknown frame"] += 1
            return None

    def _publish_cubes(self, frame):
        """PoseStamped, TwistStamped and tf for each alive cube of one CubePoses frame."""
        label = self._cube_label(frame)
        if label is None:
            return
        stamp = Time(sec=frame.stamp_sec, nanosec=frame.stamp_nanosec)
        transforms = []
        for c in frame.cubes:
            if not c.alive or not (c.HasField("position") and c.HasField("orientation")):
                continue  # stale cubes carry no pose
            p = (c.position.x, c.position.y, c.position.z)
            q = (c.orientation.x, c.orientation.y, c.orientation.z, c.orientation.w)
            p, q = frames.to_frd_vec(label, p), frames.to_frd_quat(label, q)
            pubs = self._cube_pubs(c.cube_id)

            pose = PoseStamped()
            pose.header.stamp = stamp
            pose.header.frame_id = FRAME_FRD
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = p
            o = pose.pose.orientation
            o.x, o.y, o.z, o.w = q
            pubs.pose.publish(pose)
            self._counts["cube poses"] += 1

            tf = TransformStamped()
            tf.header = pose.header
            tf.child_frame_id = f"cube_{c.cube_id}"
            tr = tf.transform.translation
            tr.x, tr.y, tr.z = p
            r = tf.transform.rotation
            r.x, r.y, r.z, r.w = q
            transforms.append(tf)

            if c.HasField("velocity"):  # only the tracker's kf filter sets it
                v = frames.to_frd_vec(label, (c.velocity.x, c.velocity.y, c.velocity.z))
                if pubs.velocity is None:
                    topic = f"{TOPIC_PREFIX}/cube_{c.cube_id}/velocity"
                    pubs.velocity = self.create_publisher(TwistStamped, topic, qos_profile_sensor_data)
                    self.get_logger().info(f"new cube velocity -> {topic}")
                twist = TwistStamped()
                twist.header = pose.header
                lin = twist.twist.linear
                lin.x, lin.y, lin.z = v
                pubs.velocity.publish(twist)
        if transforms:
            self._tf.sendTransform(transforms)

    def _summary(self):
        counts, self._counts = self._counts, collections.Counter()
        if not counts:
            self.get_logger().info(f"last {SUMMARY_PERIOD_S:.0f} s: no samples on {self._key_expr}")
            return
        parts = ", ".join(f"{name} {n}" for name, n in sorted(counts.items()))
        self.get_logger().info(f"last {SUMMARY_PERIOD_S:.0f} s: {parts}")
