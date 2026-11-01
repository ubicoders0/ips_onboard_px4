#!/bin/bash
# Flash the PX4 fork onto the FMU (px4_fmu-v5) and bring the onboard container
# back afterwards. Run from anywhere on the Jetson:
#
#   ./flash.sh                # reboot the FMU into its bootloader over ROS 2, then flash
#   ./flash.sh --no-reboot    # skip that, e.g. the FMU is not running the uXRCE-DDS client
#
# Steps:
#   1. if the onboard container runs and /fmu/out topics are visible, send
#      VEHICLE_CMD_PREFLIGHT_REBOOT_SHUTDOWN (246) with param1 3 (reboot to
#      bootloader) on /fmu/in/vehicle_command;
#   2. docker compose stop (MicroXRCEAgent releases the FMU's USB port);
#   3. make px4_fmu-v5_default upload in the PX4-Autopilot dev container;
#   4. docker compose up -d;
#   5. print the command that echoes /fmu/out/ubicoders_ips_debug.
set -e

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR=/home/el/Github/PX4-Autopilot
TARGET=px4_fmu-v5_default

usage() {
    sed -n '2,6p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

reboot=1
case "${1-}" in
    "") ;;
    --no-reboot) reboot=0 ;;
    -h | --help) usage; exit 0 ;;
    *) echo "flash.sh: unknown argument '$1'" >&2; usage >&2; exit 2 ;;
esac
if [ $# -gt 1 ]; then
    echo "flash.sh: too many arguments" >&2
    usage >&2
    exit 2
fi

cd "$REPO_DIR"

# 1. Reboot to bootloader from ROS 2 -----------------------------------------
if [ "$reboot" -eq 1 ]; then
    echo "==> [1/5] reboot the FMU into its bootloader over ROS 2"
    if docker compose ps --status running --services 2>/dev/null | grep -qx onboard; then
        # `timeout` runs inside the container so nothing is left behind there.
        if docker compose exec -T onboard /app/entrypoint.sh \
                timeout 20 ros2 topic list 2>/dev/null | grep -q '^/fmu/out/'; then
            echo "    /fmu/out topics visible: sending VehicleCommand 246 (param1 3) on /fmu/in/vehicle_command"
            if docker compose exec -T onboard /app/entrypoint.sh \
                    timeout 20 ros2 topic pub --once --qos-reliability best_effort \
                    /fmu/in/vehicle_command px4_msgs/msg/VehicleCommand \
                    "{command: 246, param1: 3.0, target_system: 1, target_component: 1, source_system: 1, source_component: 1, from_external: true}"; then
                echo "    sent; waiting 2 s for the FMU to reboot"
                sleep 2
            else
                echo "    WARNING: publishing the reboot command failed; the uploader will try its own reboot" >&2
            fi
        else
            echo "    no /fmu/out topics (no uXRCE-DDS session): skipping the ROS 2 reboot"
        fi
    else
        echo "    onboard container not running: skipping the ROS 2 reboot"
    fi
else
    echo "==> [1/5] --no-reboot: not sending the reboot command"
fi

# 2. Free the FMU's USB port --------------------------------------------------
echo "==> [2/5] docker compose stop (MicroXRCEAgent releases the FMU's USB port)"
docker compose stop

# 3. Build and upload ---------------------------------------------------------
echo "==> [3/5] make $TARGET upload in $PX4_DIR"
echo "    If the uploader keeps printing 'attempting reboot' and never finds the"
echo "    bootloader, unplug the FMU's USB cable and plug it back in: it then"
echo "    catches the bootloader during the power-up."
cd "$PX4_DIR"
if ! docker compose run --rm px4 make "$TARGET" upload; then
    echo "flash.sh: build or upload failed; the onboard container is stopped." >&2
    echo "          Fix it and rerun ./flash.sh --no-reboot, or start the container again with:" >&2
    echo "          cd $REPO_DIR && docker compose up -d" >&2
    exit 1
fi

# 4. Back to the onboard container --------------------------------------------
echo "==> [4/5] docker compose up -d in $REPO_DIR"
cd "$REPO_DIR"
docker compose up -d

# 5. How to check ------------------------------------------------------------
echo "==> [5/5] done. Once the agent has a session (docker compose logs -f), check PX4's echo with:"
echo "    docker compose exec onboard /app/entrypoint.sh ros2 topic echo --qos-reliability best_effort /fmu/out/ubicoders_ips_debug"
