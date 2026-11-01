"""Entry point: ``rosrun ips_ros1_bridge bridge [--device <dev>] [--id <id>] [--enu]``.
``scripts/bridge`` calls ``main``; ``python3 -m ips_ros1_bridge`` runs the same code.

Environment: ``IPS_DEVICE`` (publisher device when ``--device`` is not given;
default ``*``, any device), ``ZENOH_CONNECT`` (comma-separated Zenoh endpoints,
e.g. ``tcp/192.168.1.10:7447``; unset means multicast scouting), and
``ROS_MASTER_URI`` (read by rospy).

Derived cube outputs are FRD (frame ``ips_frd``) by default and ENU with a
``base_link`` body (frame ``ips_enu``) with ``--enu``; see ``frames``.
"""

import argparse
import os
import sys
from typing import List, Optional


def main(argv=None):
    # type: (Optional[List[str]]) -> int
    args_in = sys.argv[1:] if argv is None else argv
    # Drop ROS remappings (name:=value, __name:=..., __log:=...) that roslaunch
    # appends: the rule of rospy.myargv, without importing rospy, so --help
    # works without a ROS environment.
    args_in = [a for a in args_in if ":=" not in a]
    parser = argparse.ArgumentParser(
        prog="rosrun ips_ros1_bridge bridge",
        description="Bridge the ws-ips Zenoh topics (<device>/ws_ips/*/zenoh/*) to ROS 1: "
        "raw mirrors on /ips/<topic>[/<instance>], and per alive cube "
        "/ips/cube_<id>/pose, /ips/cube_<id>/velocity and tf. "
        "`python3 -m ips_ros1_bridge` takes the same arguments.",
    )
    parser.add_argument(
        "--device",
        help="publisher device segment of the Zenoh key (default: $IPS_DEVICE, else '*' = any device)",
    )
    parser.add_argument("--id", help="optional instance id; the node becomes ips_bridge_<id>")
    parser.add_argument(
        "--enu",
        action="store_true",
        help="publish cube poses, velocities and tf in ENU world with a base_link body "
        "(x forward, y left, z up; frame ips_enu), the convention of MAVROS's "
        "/mavros/vision_pose/pose, instead of FRD world and body (frame ips_frd). "
        "Either way each CubePoses message is relabelled from its `frame` field "
        "(RDF, FRU, FRD; empty = RDF) first; raw mirrors are unchanged",
    )
    args = parser.parse_args(args_in)
    device = args.device or os.environ.get("IPS_DEVICE") or "*"

    from .node import run
    from .zenoh_io import connect_endpoints

    return run(device, args.id, args.enu, connect_endpoints(os.environ.get("ZENOH_CONNECT")))


if __name__ == "__main__":
    sys.exit(main())
