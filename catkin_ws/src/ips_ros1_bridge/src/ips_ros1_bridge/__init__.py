"""ips_ros1_bridge: a ROS 1 (Noetic) bridge for the ws-ips indoor positioning system.

Subscribes over Zenoh to every topic the ws-ips workspace publishes
(``<device>/ws_ips/*/zenoh/*``, protobuf), converts each sample by field name
to its ROS 1 message (``ips_msgs`` for ``custom/*``, the same-named ROS
package otherwise) and republishes it, plus per-cube PoseStamped, TwistStamped
and tf for ``custom/CubePoses``. Run with ``rosrun ips_ros1_bridge bridge --help``
(or ``python3 -m ips_ros1_bridge --help``, the same entry point).

Modules: ``convert`` (protobuf -> ROS, no master needed), ``frames``
(``CubePoses.frame`` label -> FRD, and FRD -> ENU / base_link for MAVROS),
``zenoh_io`` (key, encoding, session), ``node`` (the rospy node).
"""
