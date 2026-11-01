"""Bridge cube pose / velocity (ENU) -> the messages MAVROS takes as vision input.

Pure functions over genpy messages: importable and testable without a ROS
master (only ``geometry_msgs`` is needed).

Input: ``ips_ros1_bridge --enu`` publishes ``/ips/cube_<id>/pose``
(geometry_msgs/PoseStamped) and ``/ips/cube_<id>/velocity``
(geometry_msgs/TwistStamped, linear only), frame id ``ips_enu``: world ENU
(x east, y north, z up, metres; north := the IPS forward axis), orientation
rotating the cube's ``base_link`` body (x forward, y left, z up) into that
world. That is exactly what MAVROS expects, so nothing is rotated here.

Output:

- ``/mavros/vision_pose/pose`` (geometry_msgs/PoseStamped): position copied,
  orientation copied and normalised, ``header.frame_id`` ``map``,
  ``header.stamp`` the given time. MAVROS's vision_pose plugin converts ENU ->
  NED and base_link -> aircraft (FRD) itself and sends
  VISION_POSITION_ESTIMATE, using the stamp (time-synced to PX4) as the
  sample time. The bridge's stamp is the camera capture time on the IPS
  server's clock, which MAVROS cannot relate to PX4's, hence a local stamp.
- ``/mavros/vision_speed/speed_twist`` (geometry_msgs/TwistStamped): linear
  velocity copied (ENU, m/s), angular zero (MAVROS sends linear only),
  ``frame_id`` ``map``, the given stamp. MAVROS converts ENU -> NED and sends
  VISION_SPEED_ESTIMATE.

A pose whose orientation is not a usable quaternion (norm 0 or not finite) or
whose position is not finite, and a velocity that is not finite, are rejected
(None): MAVROS would forward NaN into EKF2.
"""

import math
from typing import Any, Optional, Tuple

from geometry_msgs.msg import PoseStamped, TwistStamped

Quat = Tuple[float, float, float, float]

EXPECTED_FRAME = "ips_enu"  # the bridge's frame id for the ENU cube pose (--enu)
MAVROS_FRAME = "map"  # header.frame_id of what goes to MAVROS (ENU world)


def normalized_quaternion(q):
    # type: (Quat) -> Optional[Quat]
    """(x, y, z, w) scaled to unit norm; None if the norm is 0 or not finite."""
    x, y, z, w = (float(c) for c in q)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(n) or n == 0.0:
        return None
    return (x / n, y / n, z / n, w / n)


def _finite(*values):
    # type: (float) -> bool
    return all(math.isfinite(v) for v in values)


def vision_pose(msg, stamp):
    # type: (Any, Any) -> Optional[PoseStamped]
    """Bridge PoseStamped (ENU) -> a new PoseStamped for ``/mavros/vision_pose/pose``.

    ``stamp`` is the reception time (``rospy.Time``). None if the pose is not
    usable (see the module docstring).
    """
    p, o = msg.pose.position, msg.pose.orientation
    q = normalized_quaternion((o.x, o.y, o.z, o.w))
    if q is None or not _finite(p.x, p.y, p.z):
        return None
    out = PoseStamped()
    out.header.stamp = stamp
    out.header.frame_id = MAVROS_FRAME
    out.pose.position.x, out.pose.position.y, out.pose.position.z = p.x, p.y, p.z
    oo = out.pose.orientation
    oo.x, oo.y, oo.z, oo.w = q
    return out


def vision_speed(msg, stamp):
    # type: (Any, Any) -> Optional[TwistStamped]
    """Bridge TwistStamped (ENU) -> a new TwistStamped for ``/mavros/vision_speed/speed_twist``.

    Linear part only; None if it is not finite.
    """
    v = msg.twist.linear
    if not _finite(v.x, v.y, v.z):
        return None
    out = TwistStamped()
    out.header.stamp = stamp
    out.header.frame_id = MAVROS_FRAME
    out.twist.linear.x, out.twist.linear.y, out.twist.linear.z = v.x, v.y, v.z
    return out
