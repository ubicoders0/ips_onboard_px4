"""``ros2 run ips_ros2_bridge bridge`` / ``python3 -m ips_ros2_bridge``: bridge
every ws-ips Zenoh topic into ROS 2. ``main`` is the ``bridge`` console script.

Subscribes once to ``<device>/ws_ips/*/zenoh/*`` and republishes each sample as
a ROS 2 message (see ``node`` for the topic names). Stops cleanly on SIGINT or
SIGTERM: the Zenoh session is closed, then rclpy is shut down.
"""

import argparse
import os
import sys

import rclpy
import zenoh
from rclpy.executors import ExternalShutdownException
from rclpy.utilities import remove_ros_args

from . import zenoh_io
from .node import FRAME_ENU, FRAME_WORLD, BridgeNode, ros_token

EPILOG = """\
environment:
  IPS_DEVICE     device segment when --device is not given (default '*', any device)
  ZENOH_CONNECT  comma-separated Zenoh endpoints, e.g. tcp/192.168.1.10:7447;
                 when set the session runs in client mode and connects only to them,
                 otherwise it uses the default config (peer, multicast scouting)
  ROS_DOMAIN_ID  inherited by rclpy as usual
"""


def parse_args(argv):
    ap = argparse.ArgumentParser(
        prog="ros2 run ips_ros2_bridge bridge",
        description="Republish every ws-ips Zenoh topic (<device>/ws_ips/*/zenoh/*) as ROS 2 topics. "
        "`python3 -m ips_ros2_bridge` takes the same arguments.",
        epilog=EPILOG,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument("--device", help="publisher device segment (default: IPS_DEVICE or '*')")
    ap.add_argument("--id", help="optional instance id; the node becomes ips_bridge_<id>")
    ap.add_argument(
        "--enu",
        action="store_true",
        help=f"rotate the derived pose/velocity/tf outputs from the IPS world frame (RDF) to ENU "
        f"and name the frame {FRAME_ENU} instead of {FRAME_WORLD}",
    )
    return ap.parse_args(argv)


def main(argv=None):
    argv = sys.argv if argv is None else argv
    args = parse_args(remove_ros_args(args=argv)[1:])
    device = args.device or os.environ.get("IPS_DEVICE") or "*"
    expr = zenoh_io.key_expr(device)
    endpoints = zenoh_io.endpoints_from_env()
    node_name = ros_token(f"ips_bridge_{args.id}") if args.id else "ips_bridge"

    rclpy.init(args=argv)
    node = BridgeNode(node_name, expr, enu=args.enu)
    log = node.get_logger()
    session = subscriber = None
    status = 0
    try:
        session = zenoh_io.open_session(endpoints)
        subscriber = zenoh_io.subscribe(session, expr, node.enqueue)
        via = f"client of {', '.join(endpoints)}" if endpoints else "peer, multicast scouting"
        log.info(
            f"bridging {expr} (zenoh {via}) -> /ips/<topic>[/<instance>]; "
            f"cube frames in {FRAME_ENU if args.enu else FRAME_WORLD}"
        )
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except zenoh.ZError as e:
        log.error(f"zenoh: {e}")
        status = 1
    finally:
        if subscriber is not None:
            subscriber.undeclare()
        if session is not None:
            session.close()
        node.destroy_node()
        rclpy.try_shutdown()
        print("ips_bridge stopped", file=sys.stderr)
    return status


if __name__ == "__main__":
    sys.exit(main())
