# Architecture: IPS to PX4 and back, for a first-time reader

This page explains what runs on this drone, which program talks to which, on
what topic, in what format, and what each line of `.env` changes. Read it
first. The deeper documents it points to assume you know what is on this page.

Everything described here was running and verified on the drone on
2026-11-01, including a Position-mode hover with the IPS fused.

---

## 1. The picture in one paragraph

Ceiling cameras and a PC (the **IPS server**) track a **cube** with markers
on the drone and publish its pose on the room network. On the drone, a
**Jetson** runs one Docker container with four programs. They receive that
pose, convert it into PX4's format and push it over a USB cable into the
**FMU**, the flight controller running PX4. PX4's estimator, **EKF2**, fuses
it with the IMU and the H-Flow sensor, and the drone flies on the result.
PX4's own estimate flows back the same way to ROS 2 on the Jetson, and from
there back to the IPS server, so the server can draw what PX4 thinks next to
what the cameras see.

```mermaid
flowchart LR
    subgraph room["Room"]
        ips["IPS server (ws-ips)<br/>Zenoh, protobuf CubePoses"]
    end
    subgraph jetson["Jetson: one Docker container"]
        bridge["bridge<br/>Zenoh -> ROS 2 /ips/*"]
        to_px4["ips_to_px4<br/>/ips/cube_0/pose -> /fmu/in/vehicle_visual_odometry"]
        agent["MicroXRCEAgent<br/>ROS 2 <-> USB serial"]
        to_ips["px4_to_ips<br/>/fmu/out/* -> Zenoh px4_cube_poses"]
    end
    subgraph fmu["FMU v5: PX4 fork ubicoders_v1.17.0"]
        client["uxrce_dds_client"]
        ekf["EKF2"]
        dbg["ubicoders_ips_debug"]
    end
    ips -->|"elcom/ws_ips/ips_track/zenoh/cube_poses"| bridge
    bridge --> to_px4 --> agent
    agent ==>|"/dev/ttyACM0"| client
    client --> ekf
    client --> dbg
    ekf --> client
    client ==> agent
    agent -->|"/fmu/out/vehicle_local_position_v1<br/>/fmu/out/vehicle_attitude"| to_ips
    to_ips -->|"jon/fmc/ros2/zenoh/px4_cube_poses"| ips
```

Two protocols carry everything:

- **Zenoh** on the room network. The IPS server publishes **protobuf**
  messages on string keys. `sb topic list` on the Jetson shows the keys.
- **ROS 2** (Jazzy) inside the container, plus **uXRCE-DDS** over the USB
  cable, which is how a ROS 2 topic reaches PX4 and how PX4's topics come out.

---

## 2. What runs where

| Where | Program | Started by | Job |
|---|---|---|---|
| IPS server | `ws-ips` (`ips_detect-sb00..03`, `ips_track`) | the server | Detects markers per camera, fuses them into cube poses, publishes both over Zenoh |
| Jetson | `bridge` (package `ips_ros2_bridge`) | the launch file | Subscribes to every ws-ips Zenoh key, republishes as ROS 2 `/ips/*`, derives one pose per cube in PX4's axis convention |
| Jetson | `ips_to_px4` (package `ips_px4_link`) | the launch file | Turns the tracked cube's pose into `px4_msgs/VehicleOdometry` on `/fmu/in/vehicle_visual_odometry` |
| Jetson | `px4_to_ips` (package `ips_px4_link`) | the launch file | Reads PX4's local position and attitude, publishes them to the IPS server as a `CubePoses` protobuf |
| Jetson | `MicroXRCEAgent serial --dev /dev/ttyACM0` | the launch file, respawned 2 s after it exits | The ROS 2 end of the USB link |
| FMU | `uxrce_dds_client` (stock PX4 module) | `rc.ubicoders_ips` at boot | The PX4 end of the USB link, maps `/fmu/in` and `/fmu/out` topics to uORB |
| FMU | `ekf2` (stock) | PX4 boot | Fuses IMU, IPS pose, optical flow and range into `vehicle_local_position` |
| FMU | `ubicoders_ips_debug` (fork module) | `rc.ubicoders_ips` at boot | One summary message that shows what PX4 received and what EKF2 fuses |

The four Jetson programs live in one container, service `onboard` in
[`compose.yaml`](compose.yaml), image `ips_ros2_bridge:latest`, started by
`ros2 launch ips_px4_link onboard.launch.py`
([`onboard.launch.py`](ros2_ws/src/ips_px4_link/launch/onboard.launch.py)).
In `docker compose logs` their lines are prefixed `[bridge-1]`,
`[ips_to_px4-2]`, `[px4_to_ips-3]`, `[agent-4]`. The container uses the host's
network (Zenoh and DDS discovery), the host's `/dev` (the USB port) and
restarts itself unless stopped.

```bash
cd ~/Github/ips_onboard_px4
docker compose up -d          # start (or recreate after editing .env or compose.yaml)
docker compose logs -f        # watch all four
docker compose stop           # stop all four
```

Each node prints a one-line summary every 5 s. A healthy log looks like:

```
[bridge-1]     last 5 s: /ips/cube_poses 450, /ips/markers/sb00 430, ... cube poses 450
[ips_to_px4-2] last 5 s: 450 poses -> /fmu/in/vehicle_visual_odometry (...)
[px4_to_ips-3] last 5 s: 250 CubePoses -> jon/fmc/ros2/zenoh/px4_cube_poses (250 alive, 250 as cube 0, ...)
```

A `WARN` line that repeats every 5 s names what is missing: `no pose yet on
/ips/cube_<id>/pose` means the IPS does not publish that cube id (check
`IPS_CUBE_ID`), `no local position yet on /fmu/out/vehicle_local_position_v1`
means the USB link to PX4 is not up yet.

---

## 3. The Zenoh side

The bridge subscribes to one wildcard key, `<device>/ws_ips/*/zenoh/*`.
`<device>` is `IPS_DEVICE`, default `*`, meaning any IPS server. On this
network the server's device name is `elcom`.

| Direction | Zenoh key | Payload | Who |
|---|---|---|---|
| in | `elcom/ws_ips/ips_track/zenoh/cube_poses` | `custom/CubePoses`: every cube seen since start, `alive` true or false, position, rotation, quaternion, velocity, `frame` label | published by the server, read by the bridge, about 90 Hz |
| in | `elcom/ws_ips/ips_detect-sbNN/zenoh/markers` | `custom/MarkerDetections`: raw per-camera marker corners | published by the server, mirrored by the bridge, about 80 Hz per camera |
| out | `jon/fmc/ros2/zenoh/px4_cube_poses` | `custom/CubePoses` with exactly one cube: PX4's estimate of the cube centre | published by `px4_to_ips`, 50 Hz, read by the server's visualiser |

The outgoing key is deliberately outside `*/ws_ips/*`. If it matched the
bridge's wildcard the bridge would republish PX4's own estimate as an IPS
pose and feed it back into PX4.

The protobuf definitions are in [`messages/custom/`](messages/custom/). The
ROS 2 mirrors of them, same names and fields, are in
[`ros2_ws/src/ips_msgs`](ros2_ws/src/ips_msgs).

---

## 4. The ROS 2 side: every topic

All topics below use the sensor-data QoS: best effort, keep last 5. A
subscriber with the ROS 2 default (reliable) receives nothing. From the
command line always add `--qos-reliability best_effort`.

### 4a. IPS topics, published by the bridge

| Topic | Type | Rate | Contents |
|---|---|---|---|
| `/ips/cube_poses` | `ips_msgs/msg/CubePoses` | 90 Hz | The server's message copied field by field, in the server's axis convention (`frame`, `FRU` on this server) |
| `/ips/markers/sb00` .. `sb03` | `ips_msgs/msg/MarkerDetections` | 80 Hz each | Raw detections per camera |
| `/ips/cube_<id>/pose` | `geometry_msgs/msg/PoseStamped` | 90 Hz | Cube centre and orientation, relabelled to **FRD**, frame id `ips_frd`. Only for cubes with `alive` true |
| `/ips/cube_<id>/velocity` | `geometry_msgs/msg/TwistStamped` | 90 Hz | Linear velocity, FRD. Only published when the server's tracker runs its `kf` filter |
| `/tf` | `ips_frd` -> `cube_<id>` | 90 Hz | Same pose as `/ips/cube_<id>/pose` |

Header stamps are the camera capture time on the server, not the Jetson's
clock.

### 4b. Into PX4, published by `ips_to_px4`

| Topic | Type | Rate | Contents |
|---|---|---|---|
| `/fmu/in/vehicle_visual_odometry` | `px4_msgs/msg/VehicleOdometry` | 90 Hz, one per pose | `position` in NED (the `ips_frd` position unchanged), `q` as (w, x, y, z), `velocity` NaN unless `IPS_SEND_VELOCITY=1`, `timestamp` the Jetson's time at reception |

PX4 reads NaN as "not provided". With `IPS_SEND_ORIENTATION=0` the whole
quaternion is NaN and EKF2 gets no yaw from the IPS.

### 4c. Out of PX4, published by the agent

Only the topics this project uses are listed. The full set is `publications:`
in the firmware's `dds_topics.yaml`.

| Topic | Type | Rate | Contents | Used by |
|---|---|---|---|---|
| `/fmu/out/vehicle_local_position_v1` | `px4_msgs/msg/VehicleLocalPosition` | 50 Hz | EKF2's position and velocity, NED, with `xy_valid` and `z_valid` | `px4_to_ips`, you |
| `/fmu/out/vehicle_attitude` | `px4_msgs/msg/VehicleAttitude` | 100 Hz | `q` body FRD to NED | `px4_to_ips`, you |
| `/fmu/out/ubicoders_ips_debug` | `px4_msgs/msg/UbicodersIpsDebug` | 90 Hz, 10 Hz with no IPS | What PX4 received from the IPS, raw flow and range, which fusion case is live, EKF2's output | you, for debugging |
| `/fmu/out/estimator_status_flags` | `px4_msgs/msg/EstimatorStatusFlags` | 1 to 5 Hz | EKF2's control flags: `cs_ev_pos`, `cs_ev_yaw`, `cs_opt_flow`, `cs_rng_hgt` ... | you |
| `/fmu/out/vehicle_status_v1`, `/fmu/out/vehicle_control_mode` | | 2 Hz | Flight mode, armed state | you |
| `/fmu/out/manual_control_setpoint` | | 20 Hz | RC stick positions | you |
| `/fmu/out/timesync_status` | | 10 Hz | Clock offset between Jetson and FMU | you |

**The `_v1` suffix.** PX4 1.17 versions some messages. A message whose
definition has `MESSAGE_VERSION` above 0 gets `_v<N>` appended to its DDS
topic name. `VehicleLocalPosition` and `VehicleStatus` are version 1, so
their topics end in `_v1`. `VehicleAttitude`, `VehicleOdometry` and
`UbicodersIpsDebug` are version 0 and have no suffix. The names in
`dds_topics.yaml` are written without the suffix; the firmware adds it.

**Domain.** The nodes run on `ROS_DOMAIN_ID` 0. PX4's client uses its own
parameter `UXRCE_DDS_DOM_ID`, also 0. They must match.

### 4d. Back to the server, published by `px4_to_ips`

For every `vehicle_local_position_v1` sample, one `CubePoses` protobuf on
`jon/fmc/ros2/zenoh/px4_cube_poses`:

- The orientation is **PX4's attitude**, nothing from the IPS enters it.
- The position is PX4's FMU position plus the lever arm (`IPS_PX4_LEVER_ARM`)
  rotated by PX4's attitude, so it is the cube centre again.
- Both are relabelled from FRD into `IPS_PX4_FRAME` (`FRU`), the server's
  convention.
- `cube_id` is `IPS_CUBE_ID` while the IPS currently detects that cube, else
  -1 (as uint32, 4294967295) with `alive` false. The key, not the id, says
  the pose is PX4's.
- Nothing is published while PX4's position is not valid or while no local
  position arrives at all.

---

## 5. `.env` and the other knobs

[`compose.yaml`](compose.yaml) passes these variables into the container by
name. [`.env`](.env) sets them for this drone; a variable not set anywhere
takes the default. After editing `.env`, run `docker compose up -d` to
recreate the container.

| Variable | On this drone | Default | What it changes |
|---|---|---|---|
| `IPS_CUBE_ID` | `0` | `0` | Which cube is the drone. `ips_to_px4` forwards `/ips/cube_<id>/pose`, `px4_to_ips` reports PX4's estimate as this id. **If the IPS does not track this id, nothing reaches PX4** and `ips_to_px4` warns `no pose yet` every 5 s. Cube k owns marker ids 5k to 5k+4 |
| `IPS_DEVICE` | unset | `*` | Which IPS server the bridge listens to. `*` is any |
| `ZENOH_CONNECT` | unset | unset | Zenoh router endpoint, e.g. `tcp/192.168.1.10:7447`. Unset: multicast scouting finds the server |
| `ROS_DOMAIN_ID` | unset | `0` | ROS 2 domain. Must equal PX4's `UXRCE_DDS_DOM_ID` |
| `IPS_SEND_ORIENTATION` | unset | `1` | `1`: the IPS quaternion goes to PX4 and EKF2 takes its **yaw** from it. `0`: `q` is NaN. With the magnetometer off in the firmware, `0` leaves PX4 with no heading source |
| `IPS_SEND_VELOCITY` | unset | `0` | `1`: forward `/ips/cube_<id>/velocity`. Only has an effect if the server's tracker publishes velocity and the firmware enables EV velocity fusion (it does not today) |
| `IPS_PX4_FRAME` | unset | `FRU` | Axis convention `px4_to_ips` publishes in. Keep equal to the server's `output_frame.yaml`. The bridge logs `cube poses arrive as FRU` |
| `IPS_PX4_LEVER_ARM` | unset | `0,0,-0.20` | Cube centre relative to the FMU, body FRD, metres. Must equal `EKF2_EV_POS_X/Y/Z` in the firmware |
| `IPS_PX4_ZENOH_KEY` | unset | `jon/fmc/ros2/zenoh/px4_cube_poses` | Where PX4's estimate is published |

Things that are **not** in `.env` and live in the PX4 firmware instead:
whether EKF2 fuses the IPS at all, the lever arm PX4 uses, the delay, the
noise, the USB port's role. Section 6.

---

## 6. The PX4 side

The FMU runs the fork `ubicoders_v1.17.0` of PX4, target `px4_fmu-v5_default`,
repo `../PX4-Autopilot`. Flash with `./flash.sh` from this repo after any
firmware change.

### 6a. The boot profile `rc.ubicoders_ips`

[`ROMFS/px4fmu_common/init.d/rc.ubicoders_ips`](../PX4-Autopilot/ROMFS/px4fmu_common/init.d/rc.ubicoders_ips)
runs at every boot, before EKF2 starts. It has four switches edited in the
file itself, so the firmware image defines the vehicle:

| Switch | Value today | Meaning |
|---|---|---|
| `IPS` | 1 | USB port is the DDS link (`SYS_USB_AUTO 0`, so QGC over USB does **not** work, use the TELEM1 radio). Starts `uxrce_dds_client` on `/dev/ttyACM0` and `ubicoders_ips_debug` |
| `HFLOW` | 1 | H-Flow on CAN1: DroneCAN driver on, raw flow and range published |
| `FUSE_IPS` | 1 | EKF2 fuses the IPS pose as external vision |
| `FUSE_HFLOW` | 1 | EKF2 fuses optical flow and the rangefinder |

Every parameter below is forced with `param set` on each boot. A parameter
not listed there keeps whatever QGC saved, which is how the stick-feel
parameters (`MPC_*`) are tuned without a reflash.

### 6b. What EKF2 fuses from the IPS

With `FUSE_IPS 1`:

| Parameter | Value | Effect |
|---|---|---|
| `EKF2_EV_CTRL` | 11 | bit0 horizontal position, bit1 height, bit3 **yaw**. Bit2 velocity is off |
| `EKF2_HGT_REF` | 3 | The IPS is the height reference |
| `EKF2_EV_NOISE_MD` | 1 | Noise from the parameters below, not from the message |
| `EKF2_EVP_NOISE`, `EKF2_EVA_NOISE` | 0.05 m, 0.05 rad | Trust in position and yaw |
| `EKF2_EV_DELAY` | 5 ms | Camera-to-Jetson latency, since the Jetson stamps the pose |
| `EKF2_EV_POS_X/Y/Z` | 0, 0, -0.20 m | Cube centre relative to the FMU, body FRD. Same number as `IPS_PX4_LEVER_ARM` |
| `EKF2_MAG_TYPE` | 5 | Magnetometer **off**. The IPS yaw is the only heading source |
| `EKF2_GPS_CTRL` | 0 | No GNSS |

So from the IPS quaternion EKF2 uses yaw only. Roll and pitch always come
from the IMU; PX4 never fuses them from external vision. Position and height
come from the IPS, optical flow adds velocity, the rangefinder adds height
with lower priority than the IPS.

Also set in the same block: Offboard mode on RC channel 7, switch low
Stabilized, switch high Offboard, arming without GPS allowed.

### 6c. The USB link

`uxrce_dds_client start -t serial -d /dev/ttyACM0 -b 921600` on the FMU,
`MicroXRCEAgent serial --dev /dev/ttyACM0 -b 921600` in the container. The
baud rate is ignored on USB. After the FMU boots or is replugged the agent
needs 10 to 15 s to re-establish the session and create all topics. Its log
goes `session established`, `participant created`, then a burst of `topic
created` / `datawriter created` lines. If it stops at `participant created`,
the FMU side has not finished, or something else holds the port
(`ModemManager` is active on the Jetson and is the usual suspect).

### 6d. The debug message

`/fmu/out/ubicoders_ips_debug` ([`UbicodersIpsDebug.msg`](../PX4-Autopilot/msg/UbicodersIpsDebug.msg))
is the one message to look at when something is off. It holds, side by side:
the IPS pose as PX4 received it (`ips_position`, `ips_q`, `ips_age_us`), the
raw flow and range, `ekf2_case` (0 none, 1 IPS, 2 H-Flow, 3 both, from EKF2's
own flags, so it says what is really fused, not what the switches ask for),
the `cs_*` flags, and EKF2's position and velocity in the block of the live
case. Expected on this drone: `ekf2_case` 3, `cs_ev_pos`, `cs_ev_hgt`,
`cs_ev_yaw` true, `ips_position` equal to what `/fmu/in/vehicle_visual_odometry`
carries.

---

## 7. Frames, the short version

Three axis conventions appear. The long version with the maths is
[`PX4_FRAMES.md`](ros2_ws/src/ips_ros2_bridge/PX4_FRAMES.md).

| Where | Convention | Who sets it |
|---|---|---|
| `/ips/cube_poses` and the server | `CubePoses.frame`, `FRU` on this server (x forward, y right, z up) | the server's `output_frame.yaml` |
| `/ips/cube_<id>/pose`, `/tf`, `/fmu/in/vehicle_visual_odometry`, everything in PX4 | **FRD** / NED (x forward or north, y right or east, z down) | the bridge relabels, PX4 expects this |
| `jon/fmc/ros2/zenoh/px4_cube_poses` | `IPS_PX4_FRAME`, `FRU` | `px4_to_ips` relabels back |

The IPS world origin and heading become PX4's local origin and heading. If
the IPS yaw does not match the direction the drone faces, Position mode
corrects in the wrong direction. Check before flying: carry the drone 1 m
along its nose and watch `x` rise in `/fmu/out/vehicle_local_position_v1`.

---

## 8. Looking at it

All ROS 2 commands run inside the container through the entrypoint, which
sources ROS 2 and the workspace:

```bash
R="docker exec -it ips_onboard_px4-onboard-1 /app/entrypoint.sh"
$R ros2 topic list
$R ros2 topic hz   --qos-reliability best_effort /ips/cube_0/pose
$R ros2 topic echo --qos-reliability best_effort /fmu/out/ubicoders_ips_debug
$R ros2 topic echo --qos-reliability best_effort --once /fmu/out/vehicle_local_position_v1
sb topic list                      # the Zenoh keys on the room network, including px4_cube_poses
```

Record a flight. [`ros2_ws/bags/`](ros2_ws/bags/) on the host is mounted
into the container, so the bag lands there, owned by you, ignored by git:

```bash
docker exec -it ips_onboard_px4-onboard-1 /app/entrypoint.sh ros2 bag record -o /app/ros2_ws/bags/flight_$(date +%Y%m%d_%H%M%S) /ips/cube_poses /ips/cube_0/pose /fmu/in/vehicle_visual_odometry /fmu/out/ubicoders_ips_debug /fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_attitude /fmu/out/vehicle_status_v1 /fmu/out/estimator_status_flags /fmu/out/vehicle_control_mode /fmu/out/manual_control_setpoint
```

Ctrl+C stops it; `ros2 bag info <folder>` summarises it. EKF2's innovations
and test ratios are not exported over DDS, so for those read the SD-card ulog
and align it with the bag through `/fmu/out/timesync_status`.

---

## 9. Where to go next

| Document | For |
|---|---|
| [`README.md`](README.md) | Build, run, tests, every launch parameter, troubleshooting, updating the messages |
| [`diagram.md`](diagram.md) | The design in depth: hop by hop, the four fusion cases, start-up order, bench procedure |
| [`PX4_FRAMES.md`](ros2_ws/src/ips_ros2_bridge/PX4_FRAMES.md) | The frame conversion with the maths |
| [`../PX4-Autopilot/notes/ubicoders_ips/README.md`](../PX4-Autopilot/notes/ubicoders_ips/README.md) | The boot profile: truth table, parameters per case, reading the debug message |
| [`../PX4-Autopilot/notes/ubicoders_ips/BENCH.md`](../PX4-Autopilot/notes/ubicoders_ips/BENCH.md) | Bench procedure per case and the go/no-go list |
