"""Everything the onboard computer runs, in one process tree.

    ros2 launch ips_px4_link onboard.launch.py [cube_id:=1] [device:=/dev/ttyACM0] [baud:=921600]

Starts, side by side:

- the bridge (``ips_ros2_bridge``): Zenoh (ws-ips) -> ``/ips/*``, cube poses
  relabelled into FRD (``ips_frd``); its own settings come from the environment
  (``IPS_DEVICE``, ``ZENOH_CONNECT``);
- ``ips_to_px4``: ``/ips/cube_<cube_id>/pose`` (+ ``velocity``) (FRD) ->
  ``/fmu/in/vehicle_visual_odometry`` (NED, same axes); its ``send_orientation``
  and ``send_velocity`` parameters default to ``IPS_SEND_ORIENTATION`` and
  ``IPS_SEND_VELOCITY`` from the environment;
- ``MicroXRCEAgent serial`` on the FMU's USB port: ``/fmu/in/*`` -> PX4 -> ``/fmu/out/*``.
  It is respawned if it exits (port missing, FMU unplugged or rebooting). The
  baud rate is required by its command line but has no effect on USB.

``cube_id`` defaults to ``IPS_CUBE_ID`` from the environment, else 0. Ctrl+C
(SIGINT) stops everything.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cube_id = LaunchConfiguration("cube_id")
    device = LaunchConfiguration("device")
    baud = LaunchConfiguration("baud")

    return LaunchDescription([
        DeclareLaunchArgument("cube_id", default_value=os.environ.get("IPS_CUBE_ID", "0"),
                              description="cube whose pose goes to PX4"),
        DeclareLaunchArgument("device", default_value="/dev/ttyACM0",
                              description="serial device of the FMU (uXRCE-DDS client)"),
        DeclareLaunchArgument("baud", default_value="921600",
                              description="agent baud rate (ignored on USB)"),

        Node(package="ips_ros2_bridge", executable="bridge", name="ips_bridge",
             output="screen"),

        Node(package="ips_px4_link", executable="ips_to_px4", name="ips_to_px4",
             parameters=[{"cube_id": ParameterValue(cube_id, value_type=int)}],
             output="screen"),

        ExecuteProcess(cmd=["MicroXRCEAgent", "serial", "--dev", device, "-b", baud],
                       name="agent", output="screen",
                       respawn=True, respawn_delay=2.0),
    ])
