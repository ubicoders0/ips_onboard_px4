# ips_ros1_bridge

Republishes the [ws-ips](https://github.com/ubicoders/ws-ips) indoor positioning
system's Zenoh topics as native ROS 1 Noetic messages. It subscribes to every
protobuf topic the IPS server publishes over Zenoh (fused cube poses, per-camera
marker detections), converts each frame to an `ips_msgs` message, and publishes it
under `/ips`. For each tracked cube it also publishes a `PoseStamped`, a
`TwistStamped` and a tf frame. A second node, `ips_to_mavros`, forwards one cube's
pose to MAVROS, which sends it to PX4 as a vision position estimate
([PX4 via MAVROS](#px4-via-mavros)). Both run in a Docker container on the
vehicle's companion computer (Jetson or Raspberry Pi, aarch64) next to the PX4
flight controller. Nothing is published back to the IPS server.

This branch (`ros1`) is a plain ROS 1 project: a Docker Compose file at the root
and a catkin workspace in `catkin_ws/`. [Branches](#branches) says what the other
two branches hold.

## Branches

This repository holds three independent trees, one per branch. They share the
`messages/` protobuf definitions and nothing else, and are never merged into
one another.

| Branch | What it is | Link to PX4 |
|---|---|---|
| `main` | The swarmbotix (`sb`) workspace with the Rust `cube_poses_printer`: verify the IPS Zenoh stream with the sb CLI (`sb up`, `sb topic list`). No ROS. | none |
| `ros1` | `ips_ros1_bridge`, ROS 1 Noetic: Zenoh to `/ips/*`, plus `ips_to_mavros`, which feeds one cube's pose to MAVROS on `/mavros/vision_pose/pose`. | MAVLink through MAVROS |
| `ros2` | `ips_ros2_bridge`, ROS 2 Jazzy: Zenoh to `/ips/*`, `ips_to_px4` into PX4 and `px4_to_ips` back to the IPS server. The complete pipeline, flown. | uXRCE-DDS over USB |

`ros2` is the reference. When `messages/` changes, change it there first and
copy it to the other two branches.

## Quick start

```bash
docker compose build
docker compose run --rm bridge --device elcom      # the bridge alone; Ctrl+C stops it
IPS_CUBE_ID=0 docker compose up -d onboard           # bridge --enu + ips_to_mavros, in the background
docker compose --profile onboard --profile mavros down --remove-orphans   # stop everything
```

## Prerequisites

- An aarch64 host with Docker Engine and the compose plugin (`docker compose`),
  usable by your user without `sudo`. The host does not need ROS.
- The base image `ubicoders/ros1:noetic_mavros_aarch64`: ROS 1 Noetic on Ubuntu
  20.04 (Python 3.8), aarch64 only, with MAVROS. `docker compose build` pulls it
  (about 3 GB) if it is not already local.
- The ws-ips pipeline running on the IPS server and reachable over Zenoh: either on
  the same LAN with multicast scouting (the default), or through its Zenoh router
  via `ZENOH_CONNECT`.
- For the MAVROS path only: a PX4 flight controller that speaks MAVLink on a port
  the companion can open. On this drone that is not the case today; see
  [Status](#status).

## Build and run

From the repository root:

```bash
docker compose build                                   # after any change to messages/ or catkin_ws/
docker compose run --rm bridge                         # any device; Ctrl+C stops it
docker compose run --rm bridge --device elcom --enu    # flags go after the service name
docker compose run --rm bridge --help                  # all flags
docker compose run --rm bridge bash                    # a shell with ROS and the workspace sourced
docker compose up -d                                   # the bridge alone, in the background: no flags, use the variables below
docker compose up -d onboard                           # bridge --enu + ips_to_mavros, in the background
docker compose --profile onboard logs -f onboard       # follow its output (bridge: docker compose logs -f)
docker compose --profile onboard --profile mavros down --remove-orphans   # stop all of them
```

[`compose.yaml`](compose.yaml) defines three services on one image,
`ips_ros1_bridge:latest`:

| Service | Profile | Runs | Start it with |
|---|---|---|---|
| `bridge` | none | `rosrun ips_ros1_bridge bridge [flags]` | `docker compose run --rm bridge [flags]`, or `docker compose up -d` |
| `onboard` | `onboard` | `roslaunch ips_mavros_link onboard.launch`: the bridge with `--enu` and `ips_to_mavros` | `docker compose up -d onboard` |
| `mavros` | `mavros` | `roslaunch ips_mavros_link mavros.launch fcu_url:=$MAVROS_FCU_URL`. **Untested**, see [Status](#status) | `docker compose up -d mavros` |

Naming a service on the command line enables its profile, so `up -d onboard`
starts it, and a plain `docker compose up -d` starts only `bridge`. But
`docker compose down` alone leaves `onboard` and `mavros` running; name their
profiles to stop them, `docker compose --profile onboard --profile mavros down`.
Run `bridge` or `onboard`, not both: two bridges publish every topic twice.

| Flag | Meaning |
|---|---|
| `--device <dev>` | `<device>` segment of the ws-ips keys, i.e. the IPS host's sb `device:` name. Wins over `IPS_DEVICE`. Default `*`, any device. |
| `--enu` | Publish the derived pose, velocity and tf in `ips_enu` (ENU world, `base_link` body, what MAVROS expects) instead of `ips_frd` (see [Frames](#frames)). `onboard.launch` sets it. |
| `--id <id>` | Optional. Names the node `ips_bridge_<id>` instead of `ips_bridge`. |

Arguments after the service name reach [`entrypoint.sh`](entrypoint.sh). It sources
ROS Noetic and `/app/catkin_ws/devel`, makes sure a ROS master answers
([roscore](#roscore)), then runs the command:

- no arguments, or a first argument that starts with `-`:
  `rosrun ips_ros1_bridge bridge` with the arguments;
- any other first argument: the arguments are the command itself, run in the same
  environment (`roslaunch ...`, `bash`, `rostopic hz ...`). The `onboard` and
  `mavros` services use this to run `roslaunch`.

The command receives SIGINT and SIGTERM (Ctrl+C, `docker stop`,
`docker compose down`), directly (rosrun and the entrypoint exec it) or forwarded
by the entrypoint when it runs its own roscore. The bridge then closes its Zenoh
session and the container exits 0. `python3 -m ips_ros1_bridge` runs the same code
as `rosrun ips_ros1_bridge bridge`.

### roscore

The entrypoint asks `ROS_MASTER_URI` (default `http://localhost:11311`) for a
master before it starts the command.

- **A master answers** (for example the `roscore` that MAVROS runs with on the
  host, or the one another container started): the command uses it. The
  container never starts or stops a master.
- **No master answers**: the entrypoint starts `roscore -p <port of ROS_MASTER_URI>`
  inside the container, waits up to 30 s for it, and logs it to `/tmp/roscore.log`
  in the container. With `network_mode: host` this master is reachable from the
  host and the LAN. When the command exits or the container is stopped, the
  entrypoint stops the command, then this roscore, and exits with the command's
  status.

So when `mavros` and `onboard` share the host's master, the container that started
first owns it, and stopping that container stops the master under the other one.
Start MAVROS (or anything else that owns the master) first if it should outlive
the bridge. While the container's roscore runs, a `roscore` started on the host
fails because the port is taken.

### Environment

[`compose.yaml`](compose.yaml) passes these variables through by name. A variable
that is unset on the host stays unset in the container, so the default applies;
the entrypoint drops empty values.

| Variable | Meaning | Default |
|---|---|---|
| `IPS_DEVICE` | Device segment when `--device` is not given. | `*` (any device) |
| `ZENOH_CONNECT` | Comma-separated Zenoh endpoints to connect to, e.g. `tcp/192.168.1.10:7447` (the ws-ips router). Set it when multicast scouting does not reach the IPS server (another subnet, or Wi-Fi that drops multicast). | unset (peer, multicast scouting) |
| `IPS_CUBE_ID` | The cube whose pose `ips_to_mavros` forwards (service `onboard`). | `0` |
| `IPS_SEND_VELOCITY` | `1`: `ips_to_mavros` also forwards the cube velocity to `/mavros/vision_speed/speed_twist`. | `0` (off) |
| `ROS_MASTER_URI` | The master to publish to. If nothing answers there, the container starts its own `roscore` on that port. | `http://localhost:11311` |
| `ROS_IP`, `ROS_HOSTNAME` | How this machine's ROS nodes advertise themselves. Set `ROS_IP` to the companion's LAN IP when ROS nodes on another machine read `/ips`; they cannot reach a hostname they cannot resolve. | unset |

One more variable is read by Docker Compose itself and is not passed into the
container:

| Variable | Meaning | Default |
|---|---|---|
| `MAVROS_FCU_URL` | The `fcu_url` of service `mavros`: the port where PX4 speaks MAVLink, e.g. `/dev/ttyTHS1:921600` for a serial link to TELEM2. | `/dev/ttyACM0:57600` |

```bash
IPS_DEVICE=elcom IPS_CUBE_ID=1 ZENOH_CONNECT=tcp/192.168.1.10:7447 ROS_IP=<companion-ip> docker compose up -d onboard
```

All three services use `network_mode: host` (Zenoh scouting, the ROS master and
TCPROS on the host's interfaces) and `init: true` (an init process forwards
signals to the entrypoint). They also mount `/dev`, run privileged and join the
`dialout` group, so that MAVROS can open the serial or USB link to the flight
controller.

## What it publishes

One Zenoh subscriber on `<device>/ws_ips/*/zenoh/*` receives every topic that any
ws-ips module publishes over Zenoh, now or later. Each sample's wire tag
(`application/protobuf;ros2/<pkg>/<Msg>`) selects the protobuf class and the ROS 1
type, and fields are copied by name. A publisher is created when the first sample
of its topic arrives; the log shows each mapping once:

```
new Zenoh topic elcom/ws_ips/ips_track/zenoh/cube_poses [application/protobuf;ros2/custom/CubePoses] -> /ips/cube_poses
```

| Zenoh key (ws-ips) | Protobuf | ROS 1 topic | ROS 1 type |
|---|---|---|---|
| `<device>/ws_ips/ips_track/zenoh/cube_poses` | `custom/CubePoses` | `/ips/cube_poses` | `ips_msgs/CubePoses` |
| `<device>/ws_ips/ips_detect-sbNN/zenoh/markers` | `custom/MarkerDetections` | `/ips/markers/sbNN` | `ips_msgs/MarkerDetections` |
| `<device>/ws_ips/<module>[-<instance>]/zenoh/<topic>` | `<pkg>/<Msg>` | `/ips/<topic>[/<instance>]` | `ips_msgs/<Msg>` for `custom`, otherwise `<pkg>/<Msg>` |

These raw mirrors copy every field unchanged, `CubePoses.frame` included (see
[Frames](#frames)).

Derived from each `CubePoses` frame, for every cube with `alive: true`:

| ROS 1 output | Type | Contents |
|---|---|---|
| `/ips/cube_<id>/pose` | `geometry_msgs/PoseStamped` | cube centre and orientation, frame id `ips_frd` (default) or `ips_enu` (`--enu`) |
| `/ips/cube_<id>/velocity` | `geometry_msgs/TwistStamped` | linear velocity only, same frame; published only when the tracker sets `velocity` (its `kf` filter) |
| tf `ips_frd` (or `ips_enu`) -> `cube_<id>` | on `/tf` | same pose as `/ips/cube_<id>/pose` |

Header stamps are the frame's `stamp_sec` / `stamp_nanosec`, the camera capture
time on the IPS server. Stale cubes (`alive: false`) get no derived output. The
publishers use `queue_size=1` and are not latched. Every 5 s the bridge logs how
many messages it published per topic, plus `unknown_frame=<n>` when messages
arrived with a label it does not know.

[`catkin_ws/src/ips_msgs`](catkin_ws/src/ips_msgs) holds `Vec3`, `Quat`, `Mat3`,
`MarkerDetection`, `MarkerDetections`, `CubePose` and `CubePoses`. They mirror
[`messages/custom/*.proto`](messages/custom/) with the same message names, field
names and field order, and are byte for byte the `ros2` branch's `ips_msgs`.

### Frames

ws-ips names the axis convention of every `CubePoses` message in its `frame`
field, chosen in ips_track's `output_frame.yaml`. The live server publishes `FRU`.

| Label | World and cube body axes | Note |
|---|---|---|
| `RDF` | x right, y down, z forward | the board frame. An empty `frame` (a publisher older than the field) means RDF |
| `FRD` | x forward, y right, z down | PX4's convention |
| `FRU` | x forward, y right, z up | FRD with the vertical axis flipped. The live server |

Forward is board -y, right is board +x, down is board +z. ips_track relabels the
world and the cube body the same way, so in FRD the cube's x points out of its
front face, y out of its right face and z out of its bottom face.

The `/ips/cube_poses` mirror keeps the values in whatever convention `frame`
names. For the derived outputs the bridge first relabels each message into FRD,
reading that message's own `frame` field. Each case is an exact axis permutation
with signs, no calibration:

| `frame` | Position and velocity in FRD | Quaternion (x, y, z, w) in FRD |
|---|---|---|
| `FRD` | (x, y, z) | (x, y, z, w) |
| `FRU` | (x, y, -z) | (-x, -y, z, w) |
| `RDF` or empty | (-y, x, z) | (-y, x, z, w) |

FRU to FRD is a reflection, which reverses the sense of rotation; that is why the
quaternion's x and y change sign while z does not. Any other label gets a warning,
no derived output, and a count as `unknown_frame` in the 5 s summary. The raw
mirror is still published.

The derived outputs then come in one of two modes:

| Mode | Frame id | World | Cube body | Same as |
|---|---|---|---|---|
| default | `ips_frd` | FRD: x forward, y right, z down | FRD | the `ros2` bridge's `/ips/cube_<id>/pose` |
| `--enu` | `ips_enu` | ENU: x east, y north, z up | `base_link`: x forward, y left, z up | what MAVROS expects on `/mavros/vision_pose/pose` |

With `--enu` the FRD world is taken as NED: north is the IPS forward axis, east
the IPS right axis. Then:

```
p_enu = (y, x, -z)                                for p_frd = (x, y, z); velocities alike
q_enu = NED_ENU_Q * q_frd * AIRCRAFT_BASELINK_Q   quaternions as (x, y, z, w), Hamilton product
NED_ENU_Q           = (0.7071, 0.7071, 0, 0)      half turn about (1, 1, 0)/sqrt(2)
AIRCRAFT_BASELINK_Q = (1, 0, 0, 0)                half turn about x
```

The two constants carry MAVROS's own names. MAVROS applies the same chain the
other way (ENU to NED on the left, `base_link` to aircraft on the right) before it
sends the pose to PX4, which therefore receives `q_frd` exactly (unit tested). Two
examples: a level cube facing the IPS forward axis is the identity in `ips_frd`
and (0, 0, 0.7071, 0.7071) in `ips_enu`, a yaw of +90 degrees; a cube 0.29 m above
the origin has z = -0.29 in `ips_frd` and z = +0.29 in `ips_enu`.

The bridge logs its output frame at start, and the label when it first appears
and whenever it changes. On the live server with `--enu`:

```
cube poses arrive as FRU (CubePoses.frame 'FRU'); derived outputs in ips_enu (ENU world, base_link body: x forward, y left, z up)
```

Without `--enu` the line ends in
`derived outputs in ips_frd (FRD world and body: x forward, y right, z down)`. An
unknown label logs
`unknown CubePoses.frame '<label>'; expected one of FRD, FRU, RDF: no derived cube outputs until it is one of them`.

## Check the topics

Inside the running container. `exec` skips the entrypoint, so source the workspace
yourself:

```bash
docker compose up -d onboard                 # or docker compose up -d for the bridge alone
docker compose --profile onboard exec onboard bash   # bridge alone: docker compose exec bridge bash

# in the container
source /opt/ros/noetic/setup.bash && source /app/catkin_ws/devel/setup.bash
rostopic list | grep /ips
rostopic echo /ips/cube_poses                # ends in frame: "FRU" on the live server
rostopic hz /ips/cube_1/pose                 # about 90 Hz from the live IPS server
rostopic hz /mavros/vision_pose/pose         # onboard only: the same rate
rosrun tf tf_echo ips_enu cube_1             # ips_frd for the bridge without --enu
```

Use the id of a cube that is alive (`rostopic list` shows which
`/ips/cube_<id>/pose` exist). While a `docker compose run` holds the terminal,
open a second container of the same image instead,
`docker compose run --rm bridge bash`: the entrypoint sources the workspace and,
as a master already answers, starts none. It shares the host network, so it
reaches the same master.

From a ROS 1 Noetic install outside the container, on this machine or another one:

```bash
export ROS_MASTER_URI=http://<companion-ip>:11311   # http://localhost:11311 on the companion itself
export ROS_IP=<this-machine-ip>                      # only on another machine
rostopic echo /ips/cube_1/pose                       # stock geometry_msgs: works anywhere
rosrun tf tf_echo ips_frd cube_1                     # ips_enu if the bridge runs with --enu
```

`/ips/cube_poses` and `/ips/markers/...` need `ips_msgs` on the reader's side. Build
the workspace there; `ips_ros1_bridge` and `ips_mavros_link` are pure Python and
build without zenoh or protobuf, and the output (`build/`, `devel/`) is
git-ignored:

```bash
cd catkin_ws && catkin_make && source devel/setup.bash
rostopic echo /ips/cube_poses
```

A reader on another machine also needs the companion to run with `ROS_IP` set
([Environment](#environment)).

## PX4 via MAVROS

The ROS 1 way to give PX4 the IPS pose is MAVROS: it takes a pose on
`/mavros/vision_pose/pose` and sends it to PX4 over MAVLink. The path, hop by hop:

```
ws-ips CubePoses (frame FRU)
  -> Zenoh -> ips_bridge --enu -> /ips/cube_<id>/pose          PoseStamped, frame ips_enu
  -> ips_to_mavros             -> /mavros/vision_pose/pose     PoseStamped, frame map
  -> MAVROS (ENU to NED, base_link to FRD)
  -> MAVLink VISION_POSITION_ESTIMATE
  -> PX4 uORB vehicle_visual_odometry -> EKF2
```

With velocity on, `/ips/cube_<id>/velocity` follows the same path to
`/mavros/vision_speed/speed_twist`, and MAVROS sends VISION_SPEED_ESTIMATE, which
PX4 also writes to `vehicle_visual_odometry`. The `ros2` branch feeds the same
pose to PX4 over uXRCE-DDS instead ([Branches](#branches)).

### ips_to_mavros

The catkin package [`catkin_ws/src/ips_mavros_link`](catkin_ws/src/ips_mavros_link)
holds one node, `ips_to_mavros`:

```bash
rosrun ips_mavros_link ips_to_mavros [_cube_id:=0] [_send_velocity:=true]
```

| In | Out | What it does |
|---|---|---|
| `/ips/cube_<cube_id>/pose`, `PoseStamped`, frame `ips_enu` | `/mavros/vision_pose/pose`, `PoseStamped`, frame `map` | copies the position, normalises the quaternion, stamps with `rospy.Time.now()` at reception |
| `/ips/cube_<cube_id>/velocity`, `TwistStamped` (only with `~send_velocity`) | `/mavros/vision_speed/speed_twist`, `TwistStamped`, frame `map` | copies the linear velocity (ENU, m/s), stamps at reception |

Nothing is rotated: the bridge's `--enu` output is already what MAVROS expects.
The stamp is the reception time because MAVROS time-syncs ROS time with PX4,
while the bridge's stamp is the camera time on the IPS server's clock, which
MAVROS cannot relate to PX4's.

`ips_to_mavros` refuses any pose or velocity whose frame id is not `ips_enu`. A
bridge started without `--enu` publishes FRD in `ips_frd`, and MAVROS would read
those axes as ENU. It also refuses a non-finite position or a quaternion of norm 0,
which MAVROS would pass on to EKF2. Each case is warned about once and counted in
the summary.

| Parameter | Type | Default |
|---|---|---|
| `~cube_id` | int | `IPS_CUBE_ID`, else `0` |
| `~send_velocity` | bool; also `0` / `1` or `true` / `false` | `IPS_SEND_VELOCITY`, else false |

Log lines, for cube 0:

| When | Line |
|---|---|
| start | `cube 0: forwarding /ips/cube_0/pose (expects frame ips_enu, ENU) -> /mavros/vision_pose/pose (frame map); velocity off; waiting for poses` |
| first pose | `first pose on /ips/cube_0/pose [ips_enu]: ENU (x, y, z) m, q (x, y, z, w) (...) -> /mavros/vision_pose/pose [map]` |
| every 5 s | `last 5s: 450 poses -> /mavros/vision_pose/pose (<total> total; 1 subscribers on /mavros/vision_pose/pose)`. 0 subscribers: MAVROS is not running on this master |
| every 5 s, no pose | warning `no pose yet on /ips/cube_0/pose (bridge running? cube alive? IPS_CUBE_ID?)`, or `no pose for <n> s` once poses have stopped |
| wrong frame | warning `pose frame is 'ips_frd', expected 'ips_enu': not forwarding it (start the bridge with --enu; launch/onboard.launch does)` |
| every 5 s, poses refused | warning `last 5s: <n> poses / velocities on /ips/cube_0/pose not forwarded (see the warning above)` |

### Launch files

In [`catkin_ws/src/ips_mavros_link/launch`](catkin_ws/src/ips_mavros_link/launch):

| File | Starts | Arguments |
|---|---|---|
| `onboard.launch` | the bridge with `--enu` (`required`: if it dies, roslaunch stops everything and the container exits) and `ips_to_mavros`. Opens no serial port. | `cube_id` (default `$IPS_CUBE_ID`, else 0), `send_velocity` (default `$IPS_SEND_VELOCITY`, else 0) |
| `mavros.launch` | MAVROS's own `px4.launch`, plus `/mavros/vision_speed/twist_cov` set to false | `fcu_url` (default `/dev/ttyACM0:57600`), `gcs_url` (default empty) |

Outside compose: `roslaunch ips_mavros_link onboard.launch cube_id:=1`. The compose
services `onboard` and `mavros` run these two files ([Build and run](#build-and-run));
`mavros` passes `fcu_url:=${MAVROS_FCU_URL:-/dev/ttyACM0:57600}`. MAVROS runs
separately so that it can own the flight controller link and outlive a restart of
`onboard`. Without MAVROS the topics still flow, and the `ips_to_mavros` summary
shows 0 subscribers.

Why `twist_cov`: the stock `px4_config.yaml` of MAVROS 1.20.1 sets
`vision_speed/twist_cov` true, and MAVROS then listens for velocity only on
`/mavros/vision_speed/speed_twist_cov` (`TwistWithCovarianceStamped`) and ignores
`/mavros/vision_speed/speed_twist`, where `ips_to_mavros` publishes.
`/mavros/vision_pose/pose` works with the stock config. A MAVROS started some other
way needs the same override for the velocity to arrive.

### What PX4 must have

MAVROS only delivers the pose; PX4 fuses it only if EKF2 is told to. On this drone
the fork's boot profile `rc.ubicoders_ips` (in PX4-Autopilot) sets these at every
boot. The `ros2` branch's `ARCHITECTURE.md`, sections 6 and 7, has the full picture.

| Parameter | Value on this drone | Meaning |
|---|---|---|
| `EKF2_EV_CTRL` | 11 | fuse horizontal position, height and yaw from external vision. Bit 2, velocity, is off |
| `EKF2_HGT_REF` | 3 | vision is the height reference |
| `EKF2_EV_DELAY` | 5 ms | camera-to-companion latency, since the pose is stamped on reception |
| `EKF2_EV_POS_X/Y/Z` | 0, 0, -0.20 m | lever arm: cube centre relative to the FMU, body FRD |
| `EKF2_MAG_TYPE` | 5 | magnetometer off; the vision yaw is the only heading source |
| `EKF2_GPS_CTRL` | 0 | no GNSS |

Two consequences. EKF2 takes only the yaw from the quaternion; roll and pitch come
from the IMU. And with `EKF2_EV_CTRL` 11 EKF2 does not fuse a vision velocity, so
`IPS_SEND_VELOCITY=1` has no effect on the estimate until bit 2 is set.

### Status

- **Verified: the bridge and `ips_to_mavros`.** Live against the IPS server, the
  bridge received `/ips/cube_poses` at 90.0 Hz with frame `FRU`, and
  `docker compose up -d onboard` logged the label and the no-pose warning (cube 0
  was not alive on the IPS at the time). The pose path was then verified by
  replaying a recorded flight (704 real `CubePoses`) over loopback Zenoh:
  `/ips/cube_0/pose` and `/mavros/vision_pose/pose` both at 90.06 Hz, frame id
  `map`, z = +0.29 m (up positive) where the `ros2` bridge's FRD pose has
  z = -0.29, unit quaternions. 360 ENU poses mapped back to FRD matched the `ros2`
  bridge's recorded FRD poses to 1e-15.
- **Untested: the `mavros` service and everything after it.** MAVROS has not been
  started on this drone, so nothing has yet shown PX4 receiving or fusing the pose
  from this path. The reason: the FMU's USB port `/dev/ttyACM0` is the uXRCE-DDS
  link of the `ros2` stack. The boot profile forces `SYS_USB_AUTO` 0 there, so
  MAVLink does not take the port, and the `ros2` branch's MicroXRCEAgent holds it.
  The PX4 side was deliberately left as it is. Do not start `mavros` against a port
  the agent holds.
- **What trying it would take** (not to be done now): PX4 must speak MAVLink on a
  port MAVROS can open. Either MAVLink on USB, `SYS_USB_AUTO` 2, which on this
  firmware means changing the boot profile's `IPS` switch, ends the `ros2` DDS
  link and needs a reflash; or a serial link to TELEM2 (`MAV_1_CONFIG` = TELEM 2,
  wired to a Jetson UART) with `MAVROS_FCU_URL` set to match, for example
  `/dev/ttyTHS1:921600`.

## How it works

```mermaid
flowchart LR
    subgraph server["IPS server (ws-ips)"]
        cams["cameras"] -- "images<br/>(iceoryx2, not bridged)" --> det["ips_detect-sbNN<br/>marker detections"]
        det --> track["ips_track<br/>fused cube poses"]
        det -- "custom/MarkerDetections" --> router["Zenoh router"]
        track -- "custom/CubePoses" --> router
    end

    router == "LAN, Zenoh<br/>&lt;device&gt;/ws_ips/*/zenoh/*" ==> zsub

    subgraph companion["companion computer: Jetson / Raspberry Pi, next to PX4"]
        subgraph bridge["container ips_ros1_bridge (host network)"]
            zsub["Zenoh subscriber"] --> dec["protobuf decode<br/>(/app/gen)"]
            dec --> conv["field copy into ips_msgs<br/>relabel by CubePoses.frame"]
            conv --> pubs["rospy node ips_bridge"]
        end
        pubs -.->|"registers at ROS_MASTER_URI"| master["ROS master<br/>(roscore in the container<br/>only if none answers)"]
        pubs -- "TCPROS" --> topics["/ips/&lt;topic&gt;[/&lt;instance&gt;]<br/>/ips/cube_&lt;id&gt;/pose, velocity<br/>/tf (ips_frd or ips_enu)"]
        topics --> nodes["ROS 1 nodes<br/>(rviz, ...)"]
        topics -- "ips_enu" --> link["ips_to_mavros<br/>(service onboard)"]
        link -- "/mavros/vision_pose/pose" --> mavros["MAVROS<br/>(service mavros, untested)"]
    end

    mavros -- "MAVLink<br/>VISION_POSITION_ESTIMATE" --> px4["PX4<br/>vehicle_visual_odometry"]
```

```
┌─ IPS server (ws-ips) ───────────┐       ┌─ companion computer (Jetson / Raspberry Pi) ──┐
│                                 │       │ container ips_ros1_bridge, host network       │
│ Zenoh router ───────────────────┼─LAN──▶│  Zenoh subscriber <device>/ws_ips/*/zenoh/*   │
│   ▲                ▲            │ Zenoh │        │ protobuf, typed by the wire tag      │
│   │ markers        │ cube_poses │       │        ▼                                      │
│ ips_detect-sbNN ─▶ ips_track    │       │  decode (/app/gen) ─▶ copy into ips_msgs      │
│   ▲                             │       │        │ relabel by CubePoses.frame           │
│   │ images (iceoryx2,           │       │        ▼                                      │
│   │ not bridged)                │       │  rospy node ips_bridge ──▶ ROS master         │
│ cameras                         │       │   /ips/<topic>[/<instance>]  ips_msgs         │
│                                 │       │   /ips/cube_<id>/pose        PoseStamped      │
│                                 │       │   /ips/cube_<id>/velocity    TwistStamped     │
│                                 │       │   /tf  ips_frd or ips_enu -> cube_<id>        │
│                                 │       │        │ TCPROS                               │
│                                 │       │        ▼                                      │
│                                 │       │  ips_to_mavros (service onboard, --enu)       │
│                                 │       │   /mavros/vision_pose/pose   PoseStamped      │
│                                 │       │        │                                      │
│                                 │       │        ▼                                      │
│                                 │       │  MAVROS ──MAVLink──▶ PX4 (untested here)      │
└─────────────────────────────────┘       └───────────────────────────────────────────────┘
```

Camera images stay on the IPS server. ws-ips moves them over iceoryx2 (shared
memory), which never crosses the LAN.

| Path | Contents |
|---|---|
| [`compose.yaml`](compose.yaml) | services `bridge`, `onboard` (profile `onboard`) and `mavros` (profile `mavros`), image `ips_ros1_bridge:latest`, built by `bridge` from context `.` |
| [`Dockerfile`](Dockerfile) | stage `deps`: pip packages and the protobuf modules; final stage: `catkin_make` of `catkin_ws/src` |
| [`entrypoint.sh`](entrypoint.sh) | sources ROS and the workspace, starts a roscore if none answers, runs the bridge through `rosrun` or the command it is given |
| [`messages/custom/`](messages/custom/) | `CubePoses.proto`, `MarkerDetections.proto`, as on the `ros2` branch |
| [`catkin_ws/src/ips_msgs`](catkin_ws/src/ips_msgs) | catkin message package: the ROS 1 mirrors of the protobuf messages |
| [`catkin_ws/src/ips_ros1_bridge`](catkin_ws/src/ips_ros1_bridge) | catkin Python package: `src/ips_ros1_bridge` (`zenoh_io`, `convert`, `frames`, `node`), `scripts/bridge` and the tests |
| [`catkin_ws/src/ips_mavros_link`](catkin_ws/src/ips_mavros_link) | catkin Python package: `src/ips_mavros_link` (`convert`, `node`), `scripts/ips_to_mavros`, `launch/onboard.launch`, `launch/mavros.launch` and the tests |

In the image, `/app/gen` holds the protobuf Python modules (every `.proto` under
`messages/`, include root `messages/`, so `custom/CubePoses.proto` becomes
`custom.CubePoses_pb2`), and `/app/catkin_ws/devel` holds the three packages;
`rosrun` finds the bridge at `/app/catkin_ws/devel/lib/ips_ros1_bridge/bridge` and
the other node at `/app/catkin_ws/devel/lib/ips_mavros_link/ips_to_mavros`.
MAVROS comes with the base image.
`PYTHONPATH` is `/app/gen` and `PYTHONUNBUFFERED=1`, so the log shows up at once
under `docker compose logs` too. The `deps` stage upgrades pip to 24.3.1 and pins
`eclipse-zenoh==1.5.1`, `protobuf==5.29.6`, `grpcio-tools==1.70.0` (protoc 29.x)
and `pytest==8.3.5`, the last releases that support Python 3.8. The container runs
as the base image's user `ubuntu`.

## Tests

The tests need the compiled protos, `ips_msgs`, rospy and `geometry_msgs`, but no
ROS master, so they run in the image, which holds `catkin_ws/src` as of the last
build. The files, under `catkin_ws/src/`:

| File | Covers |
|---|---|
| `ips_ros1_bridge/test/test_convert.py` | the protobuf -> `ips_msgs` copy, `frame` included |
| `ips_ros1_bridge/test/test_frames.py` | relabelling RDF, FRU and FRD into FRD; FRD -> ENU / `base_link`; MAVROS's own chain recovering the FRD quaternion |
| `ips_ros1_bridge/test/test_node.py` | the bridge's label check (unknown labels counted) and FRU input in both output modes |
| `ips_mavros_link/test/test_vision_messages.py` | `ips_to_mavros`'s messages (frame `map`, reception stamp, normalised quaternion, rejected values) and its settings |

```bash
docker compose build
docker run --rm --network none --entrypoint bash ips_ros1_bridge:latest -c \
  'source /opt/ros/noetic/setup.bash && source /app/catkin_ws/devel/setup.bash &&
   python3 -m pytest -q -p no:cacheprovider \
     /app/catkin_ws/src/ips_ros1_bridge/test /app/catkin_ws/src/ips_mavros_link/test'
```

Expected: `24 passed, 1 skipped`. The skipped test needs the `geometry_msgs`
protobuf files, which `messages/` does not hold.

## Update the messages when ws-ips changes

1. Copy the changed `.proto` files into [`messages/custom/`](messages/custom/).
   Change them on the `ros2` branch first and copy them from there
   ([Branches](#branches)); `ros2` takes them from ws-ips `messages/custom/`.
2. Mirror the change in [`catkin_ws/src/ips_msgs/msg/`](catkin_ws/src/ips_msgs/msg):
   same message names, field names and field order. The `ros2` branch's
   `ros2_ws/src/ips_msgs/msg/` files can be copied as they are. List a new message
   in `add_message_files` of `ips_msgs/CMakeLists.txt`. Types map as `double` ->
   `float64`, `float` -> `float32`, `repeated T` -> `T[]`, `bytes` -> `uint8[]`, a
   message -> its mirror; integer types, `bool` and `string` keep their names.
3. `docker compose build`. The `deps` stage recompiles every `.proto` under
   `messages/`, and `catkin_make` regenerates `ips_msgs`.

A new ws-ips topic with an existing type needs no change: the wildcard subscriber
picks it up and the topic appears under `/ips`.

## Troubleshooting

- **No `/ips` topics, and the log shows `last 5s: nothing published (no samples on ...)`.**
  The bridge receives no Zenoh data. Multicast scouting must reach the IPS server
  (same subnet, multicast not filtered); otherwise set
  `ZENOH_CONNECT=tcp/<server-ip>:7447`. If `--device` or `IPS_DEVICE` is set, try
  without it.
- **The topics are listed but a reader on another machine prints nothing.** Run
  the companion with `ROS_IP=<companion-ip>`, give the reader its own `ROS_IP`, and
  check that both use the same `ROS_MASTER_URI`.
- **`Cannot load message class for [ips_msgs/CubePoses]`.** The reader has no
  `ips_msgs`; build and source it ([Check the topics](#check-the-topics)).
- **`cannot bridge type ...` or `cannot convert ...` warnings.**
  `messages/custom/*.proto` or `ips_msgs` no longer match ws-ips; see
  [Update the messages](#update-the-messages-when-ws-ips-changes).
- **`unknown CubePoses.frame ...` and `unknown_frame=<n>` in the summary.** The
  server sends a label other than RDF, FRD, FRU or empty. `/ips/cube_poses` still
  flows, but no cube pose, velocity or tf. Fix `output_frame.yaml` on the server.
- **`ips_to_mavros` warns `pose frame is 'ips_frd', expected 'ips_enu'`.** The
  bridge it listens to runs without `--enu`, for example `docker compose up -d`
  (service `bridge`) next to a separately started `ips_to_mavros`. Use
  `docker compose up -d onboard`, which starts the bridge with `--enu`, and stop
  the other bridge.
- **`ips_to_mavros` warns `no pose yet on /ips/cube_<id>/pose`.** No pose arrives
  for that cube. Either the cube is not alive on the IPS (`rostopic echo
  /ips/cube_poses` shows `alive: False` or no such `cube_id`), or `IPS_CUBE_ID`
  names a different cube than the one on the drone (`rostopic list | grep cube_`
  shows which exist), or the bridge receives nothing (first item above).
- **`0 subscribers on /mavros/vision_pose/pose` in the `ips_to_mavros` summary.**
  MAVROS is not running, or runs on another master.
- **`docker compose down` leaves `onboard` or `mavros` running.** They sit in
  profiles, which `down` alone does not see. Use
  `docker compose --profile onboard --profile mavros down`.
- **`TF_REPEATED_DATA` warnings from tf listeners such as `tf_echo`.** ws-ips gives
  consecutive `CubePoses` frames the same capture stamp (live: about 90 frames/s,
  about 38 distinct stamps/s), and the bridge stamps tf with it. tf2 keeps the
  first transform per stamp and warns about the rest; lookups still work.
  `/ips/cube_<id>/pose` carries every frame.
- **`roscore exited before the master came up` (the entrypoint prints the end of
  the roscore log) or `roscore did not answer`.** Usually the port is taken by
  something that is not a ROS master, or the hostname does not resolve; set
  `ROS_IP` or `ROS_HOSTNAME`.
- **`exec format error` on build or start.** The base image is aarch64; build on
  the Jetson or Raspberry Pi, not on an x86_64 host.
