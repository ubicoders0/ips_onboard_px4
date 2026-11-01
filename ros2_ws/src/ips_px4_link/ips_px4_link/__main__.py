"""``ros2 run ips_px4_link ips_to_px4`` / ``python3 -m ips_px4_link``: forward
the IPS cube pose to PX4. ``main`` is the ``ips_to_px4`` console script.

Takes ROS arguments only, e.g. ``--ros-args -p cube_id:=3 -p send_velocity:=true``;
without them the parameters come from ``IPS_CUBE_ID`` (default 0),
``IPS_SEND_ORIENTATION`` (default 1) and ``IPS_SEND_VELOCITY`` (default 0).
Stops cleanly on SIGINT or SIGTERM.
"""

import sys

import rclpy
from rclpy.executors import ExternalShutdownException

from .node import IpsToPx4Node


def main(argv=None):
    argv = sys.argv if argv is None else argv
    rclpy.init(args=argv)
    node = None
    try:
        node = IpsToPx4Node()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        print("ips_to_px4 stopped", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
