#!/bin/bash
# Container entrypoint for ips_ros2_bridge. Sources ROS 2 Jazzy and the
# colcon workspace, then runs the bridge with every argument passed on.
# `docker compose run --rm bridge <args>` replaces the service command, so the
# args arrive here.
set -e

# ROS setup scripts read unset variables, so no `set -u`.
source /opt/ros/jazzy/setup.bash
source /app/ros2_ws/install/setup.bash

# What `ros2 run ips_ros2_bridge bridge` runs, minus ros2 run (it eats signals).
exec /app/ros2_ws/install/ips_ros2_bridge/lib/ips_ros2_bridge/bridge "$@"
