#!/usr/bin/env bash
# Entrypoint of the ips_ros1_bridge image (compose.yaml `entrypoint:`).
#
# 1. Source ROS Noetic and the catkin workspace (ips_msgs, ips_ros1_bridge).
# 2. If no ROS master answers at ROS_MASTER_URI (default http://localhost:11311),
#    start roscore in the background and wait until it answers. With
#    network_mode: host that master is reachable from the host too. A master
#    that already answers (for example the one mavros runs with on the host) is
#    used as is and never stopped by this script.
# 3. Run `rosrun ips_ros1_bridge bridge "$@"`. Every argument goes to the
#    bridge. rosrun execs the script, so the bridge itself gets the signals.
# 4. When the bridge exits, or the container is stopped (TERM, INT, HUP), stop
#    the bridge and then the roscore this script started, and exit with the
#    bridge's status (0 after a clean stop).
#
# Without a roscore of its own the script simply execs the bridge. With one it
# cannot exec (the trap that stops roscore would be gone), so it runs the
# bridge as a child and waits for it.

# `--`: setup.bash hands its arguments to catkin's _setup_util.py, which would
# otherwise read ours (the bridge's `--help`, for one) as its own.
source /opt/ros/noetic/setup.bash -- || exit 1
source /app/catkin_ws/devel/setup.bash -- || exit 1

log() { echo "[entrypoint] $*" >&2; }

# An empty value (`ROS_IP= docker compose up`) is no setting, and ROS warns
# about an empty ROS_IP / ROS_HOSTNAME, so drop the empty ones.
for var in ROS_MASTER_URI ROS_IP ROS_HOSTNAME IPS_DEVICE ZENOH_CONNECT; do
    [ -n "${!var:-}" ] || unset "$var"
done
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"

master_online() {
    python3 -c 'import socket, sys, rosgraph.masterapi as m
socket.setdefaulttimeout(2)
sys.exit(0 if m.is_online() else 1)' 2>/dev/null
}

if master_online; then
    log "using the ROS master at $ROS_MASTER_URI"
    exec rosrun ips_ros1_bridge bridge "$@"
fi

# roscore ignores the port in ROS_MASTER_URI (a core defaults to 11311), so
# pass it with -p. Its output goes to a file so the window shows the bridge;
# the file is printed if roscore fails to start.
port=$(python3 -c 'import os, urllib.parse as u
print(u.urlsplit(os.environ["ROS_MASTER_URI"]).port or 11311)') || {
    log "cannot parse ROS_MASTER_URI=$ROS_MASTER_URI"; exit 1; }
roscore_log=/tmp/roscore.log
log "no ROS master at $ROS_MASTER_URI; starting roscore -p $port (log: $roscore_log)"
roscore -p "$port" >"$roscore_log" 2>&1 &
roscore_pid=$!
bridge_pid=

# SIGTERM for both: background jobs of a non-interactive shell ignore SIGINT.
# `status` becomes the bridge's exit status (0 after a clean stop).
stop_all() {
    trap '' INT TERM HUP
    if [ -n "$bridge_pid" ]; then
        kill -TERM "$bridge_pid" 2>/dev/null
        wait "$bridge_pid" 2>/dev/null
        status=$?
    fi
    log "stopping roscore"
    kill -TERM "$roscore_pid" 2>/dev/null
    wait "$roscore_pid" 2>/dev/null
}
# A stop request ends the container with the bridge's status, as when the
# bridge is exec'd; 128+signal only if the signal came before the bridge ran.
status=
trap 'stop_all; exit "${status:-130}"' INT
trap 'stop_all; exit "${status:-143}"' TERM
trap 'stop_all; exit "${status:-129}"' HUP

for _ in $(seq 60); do          # up to ~30 s on a cold start
    master_online && break
    if ! kill -0 "$roscore_pid" 2>/dev/null; then
        log "roscore exited before the master came up:"
        tail -n 20 "$roscore_log" >&2
        exit 1
    fi
    sleep 0.5
done
if ! master_online; then
    log "roscore did not answer at $ROS_MASTER_URI within 30 s"
    stop_all
    exit 1
fi
log "roscore is up at $ROS_MASTER_URI"

rosrun ips_ros1_bridge bridge "$@" &
bridge_pid=$!
wait "$bridge_pid"
status=$?
bridge_pid=
stop_all
exit "$status"
