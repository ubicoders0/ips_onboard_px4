"""ips_mavros_link: IPS cube pose -> MAVROS vision pose, for PX4 over MAVLink.

Modules: ``convert`` (bridge PoseStamped / TwistStamped -> the MAVROS
messages, pure functions, no ROS master needed) and ``node`` (the rospy node
``ips_to_mavros``). ``launch/onboard.launch`` starts the bridge in ENU mode
together with this node; ``launch/mavros.launch`` starts MAVROS itself.
"""
