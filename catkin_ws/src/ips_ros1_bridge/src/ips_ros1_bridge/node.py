"""The ROS 1 node: ws_ips Zenoh topics in, ROS topics and tf out.

Per Zenoh sample (key ``<device>/ws_ips/<module>[-<instance>]/zenoh/<topic>``):

- raw mirror on ``/ips/<topic>`` (singleton module) or
  ``/ips/<topic>/<instance>`` (instanced module), typed as the resolved ROS
  class (``ips_msgs/CubePoses``, ``ips_msgs/MarkerDetections``, ...), always in
  the publisher's frame;
- for ``custom/CubePoses`` only, per alive cube: ``/ips/cube_<id>/pose``
  (geometry_msgs/PoseStamped), ``/ips/cube_<id>/velocity``
  (geometry_msgs/TwistStamped, only when the tracker sets velocity) and the tf
  ``<world> -> cube_<id>``, where ``<world>`` is ``ips_world`` (IPS RDF) or,
  with ``--enu``, ``ips_enu``.

Zenoh callbacks only enqueue; this module's main loop decodes and publishes,
so all ROS publishing happens on one thread, in arrival order.
"""

import queue
import time
from typing import Any, Dict, List, Optional, Set

import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped

from . import frames
from .convert import TypeResolver, pb_to_ros
from .zenoh_io import TopicKey, ZenohInput, parse_key, protobuf_type, subscription_key

CUBE_POSES_TYPE = "ros2/custom/CubePoses"
WORLD_FRAME = "ips_world"
ENU_FRAME = "ips_enu"
SUMMARY_PERIOD_S = 5.0


def _name_part(text):
    # type: (str) -> str
    """Make a key chunk safe as a ROS name segment (``-`` and the like -> ``_``)."""
    return "".join(c if c.isalnum() or c == "_" else "_" for c in text)


def mirror_topic(key):
    # type: (TopicKey) -> str
    """``/ips/<topic>`` or, for an instanced module, ``/ips/<topic>/<instance>``."""
    name = "/ips/" + _name_part(key.topic)
    if key.instance:
        name += "/" + _name_part(key.instance)
    return name


class Bridge(object):
    """Decodes samples and publishes them; owns the lazily created publishers."""

    def __init__(self, enu):
        # type: (bool) -> None
        self._enu = enu
        self._world = ENU_FRAME if enu else WORLD_FRAME
        self._resolver = TypeResolver(warn=rospy.logwarn)
        self._pubs = {}  # type: Dict[str, rospy.Publisher]
        self._counts = {}  # type: Dict[str, int]
        self._seen = set()  # type: Set[str]
        self._warned = set()  # type: Set[Any]
        self._tf = None  # type: Optional[tf2_ros.TransformBroadcaster]

    def handle(self, key_str, encoding, payload):
        # type: (str, str, bytes) -> None
        key = parse_key(key_str)
        topic = mirror_topic(key) if key else None
        type_name = protobuf_type(encoding)
        types = self._resolver.resolve(type_name) if type_name else None  # warns once per bad type
        if key_str not in self._seen:
            self._seen.add(key_str)
            target = topic if topic and types else "not bridged"
            rospy.loginfo("new Zenoh topic %s [%s] -> %s", key_str, encoding, target)
        if type_name is None:
            self._warn_once(
                ("encoding", encoding),
                "encoding %r is not application/protobuf;<type>; not bridging %s" % (encoding, key_str),
            )
            return
        if topic is None or types is None:
            return
        pb_cls, ros_cls = types
        try:
            pb_msg = pb_cls.FromString(payload)
            ros_msg = pb_to_ros(pb_msg, ros_cls)
        except Exception as exc:  # DecodeError, or a field that does not fit its ROS slot
            self._warn_once(("decode", key_str), "cannot convert %s as %s: %s" % (key_str, type_name, exc))
            return

        self._publish(topic, ros_cls, ros_msg)
        if type_name == CUBE_POSES_TYPE:
            self._publish_cubes(pb_msg)

    def _publish_cubes(self, frame):
        # type: (Any) -> None
        """Per alive cube: pose, velocity (when set) and tf, in the world frame."""
        stamp = rospy.Time(frame.stamp_sec, frame.stamp_nanosec)
        transforms = []  # type: List[TransformStamped]
        for cube in frame.cubes:
            # Stale cubes have their pose cleared; never publish them.
            if not (cube.alive and cube.HasField("position") and cube.HasField("orientation")):
                continue
            p = (cube.position.x, cube.position.y, cube.position.z)
            q = (cube.orientation.x, cube.orientation.y, cube.orientation.z, cube.orientation.w)
            if self._enu:
                p = frames.rdf_to_enu_vector(p)
                q = frames.rdf_to_enu_quaternion(q)
            prefix = "/ips/cube_%d" % cube.cube_id

            pose = PoseStamped()
            pose.header.stamp = stamp
            pose.header.frame_id = self._world
            pos, ori = pose.pose.position, pose.pose.orientation
            pos.x, pos.y, pos.z = p
            ori.x, ori.y, ori.z, ori.w = q
            self._publish(prefix + "/pose", PoseStamped, pose)

            if cube.HasField("velocity"):
                v = (cube.velocity.x, cube.velocity.y, cube.velocity.z)
                if self._enu:
                    v = frames.rdf_to_enu_vector(v)
                twist = TwistStamped()
                twist.header.stamp = stamp
                twist.header.frame_id = self._world
                lin = twist.twist.linear
                lin.x, lin.y, lin.z = v
                self._publish(prefix + "/velocity", TwistStamped, twist)

            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self._world
            tf.child_frame_id = "cube_%d" % cube.cube_id
            tr, rot = tf.transform.translation, tf.transform.rotation
            tr.x, tr.y, tr.z = p
            rot.x, rot.y, rot.z, rot.w = q
            transforms.append(tf)

        if transforms:
            if self._tf is None:
                self._tf = tf2_ros.TransformBroadcaster()
            self._tf.sendTransform(transforms)

    def _publish(self, topic, cls, msg):
        # type: (str, Any, Any) -> None
        pub = self._pubs.get(topic)
        if pub is None:
            pub = self._pubs[topic] = rospy.Publisher(topic, cls, queue_size=1)
        pub.publish(msg)
        self._counts[topic] = self._counts.get(topic, 0) + 1

    def _warn_once(self, tag, text):
        # type: (Any, str) -> None
        if tag not in self._warned:
            self._warned.add(tag)
            rospy.logwarn(text)

    def log_summary(self, key_expr, dropped):
        # type: (str, int) -> None
        """One line: messages published per ROS topic since the last summary."""
        counts, self._counts = self._counts, {}
        if counts:
            text = " ".join("%s=%d" % kv for kv in sorted(counts.items()))
        else:
            text = "nothing published (no samples on %s)" % key_expr
        if dropped:
            text += " dropped=%d" % dropped
        rospy.loginfo("last %.0fs: %s", SUMMARY_PERIOD_S, text)


def run(device, node_id, enu, endpoints):
    # type: (str, Optional[str], bool, List[str]) -> int
    """Start the node and bridge until SIGINT/SIGTERM or ROS shutdown."""
    name = "ips_bridge" + ("_" + _name_part(node_id) if node_id else "")
    rospy.init_node(name)  # installs rospy's SIGINT/SIGTERM handlers
    key_expr = subscription_key(device)
    bridge = Bridge(enu)
    zin = ZenohInput(key_expr, endpoints)
    rospy.loginfo(
        "listening on Zenoh %s (%s); world frame %s",
        key_expr,
        "connect " + ",".join(endpoints) if endpoints else "multicast scouting",
        ENU_FRAME if enu else WORLD_FRAME,
    )
    next_summary = time.monotonic() + SUMMARY_PERIOD_S
    try:
        while not rospy.is_shutdown():
            try:
                key_str, encoding, payload = zin.queue.get(timeout=0.1)
            except queue.Empty:
                pass
            else:
                try:
                    bridge.handle(key_str, encoding, payload)
                except Exception as exc:  # keep bridging the other topics
                    if not rospy.is_shutdown():
                        rospy.logerr("failed on %s: %s", key_str, exc)
            if time.monotonic() >= next_summary:
                bridge.log_summary(key_expr, zin.take_dropped())
                next_summary = time.monotonic() + SUMMARY_PERIOD_S
    finally:
        zin.close()
        rospy.loginfo("Zenoh session closed")
    return 0
