"""ips_px4_link: send the IPS cube pose to PX4 over uXRCE-DDS.

Run with ``ros2 run ips_px4_link ips_to_px4 [--ros-args -p cube_id:=<id>]``
(or ``python3 -m ips_px4_link ...``, the same entry point).

- ``convert``: FRD pose (and velocity) -> the field values of a PX4
  VehicleOdometry (pure Python, no rclpy, so it is unit-tested without ROS).
- ``node``: the rclpy node ``ips_to_px4``, /ips/cube_<id>/pose (+ velocity) ->
  /fmu/in/vehicle_visual_odometry.

The bridge publishes the cube pose in ``ips_frd``: FRD world, x forward (board
-y), y right (board +x), z down, metres, and the cube body relabelled to FRD.
That is already PX4's local NED frame up to the choice of north, and PX4's FRD
body, so position and velocity are forwarded unchanged and the quaternion only
changes order, (x, y, z, w) -> (w, x, y, z).
"""
