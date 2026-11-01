#!/bin/bash
# Container entrypoint for every service of the ips_ros2_bridge image. Sources
# ROS 2 Jazzy and the colcon workspace, then
#   - no arguments, or a first argument starting with `-`: runs the bridge with
#     every argument passed on, so `docker compose run --rm onboard --device elcom` works;
#   - otherwise: execs the arguments as a command. The `onboard` service passes
#     `ros2 launch ips_px4_link onboard.launch.py`, which starts the bridge,
#     ips_to_px4, px4_to_ips and MicroXRCEAgent together.
# `docker compose run --rm <service> <args>` replaces the service command, so
# the args arrive here.
set -e

# ROS setup scripts read unset variables, so no `set -u`.
source /opt/ros/jazzy/setup.bash
source /app/ros2_ws/install/setup.bash

# What `ros2 run ips_ros2_bridge bridge` runs, minus ros2 run (it eats signals).
BRIDGE=/app/ros2_ws/install/ips_ros2_bridge/lib/ips_ros2_bridge/bridge

case "${1-}" in
    "" | -*) exec "$BRIDGE" "$@" ;;
    *) exec "$@" ;;
esac
