"""ips_ros2_bridge: republish every ws-ips Zenoh topic as ROS 2 topics.

Run with ``ros2 run ips_ros2_bridge bridge [--device <dev>] [--id <id>] [--enu]``
(or ``python3 -m ips_ros2_bridge ...``, the same entry point).

- ``zenoh_io``: Zenoh session, the ws_ips key expression, key parsing.
- ``convert``: wire tag -> protobuf / ROS classes, generic protobuf -> ROS copy.
- ``frames``: fixed IPS world (RDF) -> ENU rotation for ``--enu``.
- ``node``: the rclpy node that publishes the mirror and the derived cube topics.

``ros2 run ips_ros2_bridge bridge --help`` lists the flags and environment variables.
"""
