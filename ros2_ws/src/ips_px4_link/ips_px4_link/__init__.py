"""ips_px4_link: the IPS cube pose to PX4 over uXRCE-DDS, and PX4's estimate back.

Run with ``ros2 run ips_px4_link ips_to_px4 [--ros-args -p cube_id:=<id>]``
(or ``python3 -m ips_px4_link ...``, the same entry point), and
``ros2 run ips_px4_link px4_to_ips [--ros-args -p cube_id:=<id>]``.

- ``convert``: FRD pose (and velocity) -> the field values of a PX4
  VehicleOdometry (pure Python, no rclpy, so it is unit-tested without ROS).
- ``node``: the rclpy node ``ips_to_px4``, /ips/cube_<id>/pose (+ velocity) ->
  /fmu/in/vehicle_visual_odometry.
- ``feedback``: PX4's FMU position, velocity and attitude -> one CubePose in
  the IPS server's axis convention, lever arm applied (pure Python, tested
  against the bridge's ``frames`` for an exact inverse).
- ``feedback_node``: the rclpy node ``px4_to_ips``,
  /fmu/out/vehicle_local_position_v1 + /fmu/out/vehicle_attitude ->
  custom/CubePoses on Zenoh (default key ``jon/fmc/ros2/zenoh/px4_cube_poses``).

The bridge publishes the cube pose in ``ips_frd``: FRD world, x forward (board
-y), y right (board +x), z down, metres, and the cube body relabelled to FRD.
That is already PX4's local NED frame up to the choice of north, and PX4's FRD
body, so position and velocity are forwarded unchanged and the quaternion only
changes order, (x, y, z, w) -> (w, x, y, z). ``px4_to_ips`` undoes the same
steps on the way back.
"""
