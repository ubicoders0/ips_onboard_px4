# ips_ros2_bridge

Republishes the [ws-ips](https://github.com/ubicoders/ws-ips) indoor positioning
system's Zenoh topics as native ROS 2 Jazzy messages. It subscribes to every
protobuf topic the IPS server publishes over Zenoh (fused cube poses, per-camera
marker detections), converts each frame to an `ips_msgs` message, and publishes it
under `/ips`. For each tracked cube it also publishes a `PoseStamped`, a
`TwistStamped` and a tf frame. It runs in a Docker container on the vehicle's
companion computer (Jetson or Raspberry Pi, aarch64) next to the PX4 flight
controller, and publishes nothing back to the IPS server.

The same container also feeds the PX4 flight controller: the node `ips_to_px4`
sends the tracked cube's pose to PX4 over the USB cable through the uXRCE-DDS
agent, and PX4's topics come back into ROS 2 (see [PX4 link](#px4-link)).

This branch (`ros2`) is a plain ROS 2 project. The swarmbotix (`sb`) workspace and
the Rust `cube_poses_printer` live on `main`.

> **Status.** The FMU on the drone still runs an **older firmware**: it has not
> been flashed with the PX4 fork's current build. Until `./flash.sh` has been
> run once (see [Flash the FMU](#flash-the-fmu)), the PX4 side does not behave as
> described here.

Related documents:

| Document | What it covers |
|---|---|
| [`diagram.md`](diagram.md) | The whole design for a first-time reader: hardware, data path hop by hop, frames, the boot switches, the four fusion cases, `ubicoders_ips_debug`, start-up order, troubleshooting, what is open. |
| [`ros2_ws/src/ips_ros2_bridge/PX4_FRAMES.md`](ros2_ws/src/ips_ros2_bridge/PX4_FRAMES.md) | The frame conversion step by step, and the PX4 side of it. |
| [`../PX4-Autopilot/notes/ubicoders_ips/README.md`](../PX4-Autopilot/notes/ubicoders_ips/README.md) | The PX4 boot profile `rc.ubicoders_ips`: switches, truth table, parameters per case, reading `ubicoders_ips_debug`. |
| [`../PX4-Autopilot/notes/ubicoders_ips/BENCH.md`](../PX4-Autopilot/notes/ubicoders_ips/BENCH.md) | The bench procedure per case and the go/no-go list before the first hover. |

The `../PX4-Autopilot` links assume the two repos sit side by side, as in
`/home/el/Github`.

## Quick start

```bash
docker compose up -d
```

## Prerequisites

- An aarch64 host with Docker Engine and the compose plugin. The host does not need
  ROS 2.
- The base image `ubicoders/ros2:jazzy_uxrcedds_aarch64` (ROS 2 Jazzy, aarch64
  only). `docker compose build` pulls it if it is not already local.
- The ws-ips pipeline running on the IPS server and reachable over Zenoh: either on
  the same LAN with multicast scouting (the default), or through its Zenoh router
  via `ZENOH_CONNECT`.

## Build and run

From the repository root:

```bash
docker compose build                                   # after any change to messages/ or ros2_ws/
docker compose run --rm onboard                        # bridge only, any device; Ctrl+C stops it
docker compose run --rm onboard --help                 # all bridge flags and environment variables
docker compose up                                      # bridge + ips_to_px4 + agent in one container, see PX4 link
docker compose down --remove-orphans                   # remove what `up` (or an interrupted `run`) left
```

| Flag | Meaning |
|---|---|
| `--device <dev>` | `<device>` segment of the ws-ips keys, i.e. the IPS host's sb `device:` name. Wins over `IPS_DEVICE`. Default `*`, any device. |
| `--id <id>` | Optional. Names the node `ips_bridge_<id>` instead of `ips_bridge`. |

Arguments after the service name reach [`entrypoint.sh`](entrypoint.sh). It sources
ROS 2 and `/app/ros2_ws/install`. When there are no arguments or the first one
starts with `-`, it then execs the `bridge` executable of the
`ips_ros2_bridge` package with them (`ros2 run ips_ros2_bridge bridge` and
`python3 -m ips_ros2_bridge` run the same code). It execs the executable directly
rather than through `ros2 run` so that SIGINT and SIGTERM (Ctrl+C, `docker stop`,
`docker compose down`) reach the bridge, which then closes its Zenoh session and
shuts down cleanly. Any other first argument is run as a command; that is how
the `onboard` service starts all three programs with `ros2 launch` (see
[PX4 link](#px4-link)). `docker compose run --rm onboard <flags>` runs
the bridge alone with those flags.

### Environment

[`compose.yaml`](compose.yaml) passes these variables through by name. A variable
that is unset on the host stays unset in the container, so the default applies.

| Variable | Meaning | Default |
|---|---|---|
| `IPS_DEVICE` | Device segment when `--device` is not given. | `*` (any device) |
| `ZENOH_CONNECT` | Comma-separated Zenoh endpoints, e.g. `tcp/192.168.1.10:7447` (the ws-ips router). When set, the bridge runs as a Zenoh client of them instead of scouting by multicast. | unset (peer, multicast scouting) |
| `ROS_DOMAIN_ID` | ROS 2 domain of the `/ips` topics. Use the same value on every reader. | `0` |
| `IPS_CUBE_ID` | Cube whose pose `ips_to_px4` sends to PX4 (`/ips/cube_<id>/pose`). | `0` |
| `IPS_SEND_ORIENTATION` | `1`: `ips_to_px4` sends the cube orientation as `q`; `0`: `q[0]` NaN. | `1` |
| `IPS_SEND_VELOCITY` | `1`: `ips_to_px4` sends `/ips/cube_<id>/velocity` as the NED velocity; `0`: NaN. | `0` |

```bash
IPS_DEVICE=elcom ZENOH_CONNECT=tcp/192.168.1.10:7447 ROS_DOMAIN_ID=3 docker compose up
```

The services use `network_mode: host` (Zenoh scouting and DDS discovery on the
host's interfaces), `ipc: host` (Fast DDS shared memory with ROS 2 processes on the
host) and `init: true` (an init process forwards signals to the bridge).

## What it publishes

One Zenoh subscriber on `<device>/ws_ips/*/zenoh/*` receives every topic that any
ws-ips module publishes over Zenoh, now or later. Each sample's wire tag
(`application/protobuf;ros2/<pkg>/<Msg>`) selects the protobuf class and the ROS 2
type, and fields are copied by name. A publisher is created when the first sample
of its topic arrives.

| Zenoh key (ws-ips) | Protobuf | ROS 2 topic | ROS 2 type |
|---|---|---|---|
| `<device>/ws_ips/ips_track/zenoh/cube_poses` | `custom/CubePoses` | `/ips/cube_poses` | `ips_msgs/msg/CubePoses` |
| `<device>/ws_ips/ips_detect-sbNN/zenoh/markers` | `custom/MarkerDetections` | `/ips/markers/sbNN` | `ips_msgs/msg/MarkerDetections` |
| `<device>/ws_ips/<module>[-<instance>]/zenoh/<topic>` | `<pkg>/<Msg>` | `/ips/<topic>[/<instance>]` | `ips_msgs/msg/<Msg>` for `custom`, otherwise `<pkg>/msg/<Msg>` |

Derived from each `CubePoses` frame, for every cube with `alive: true`:

| ROS 2 output | Type | Contents |
|---|---|---|
| `/ips/cube_<id>/pose` | `geometry_msgs/msg/PoseStamped` | cube centre and orientation |
| `/ips/cube_<id>/velocity` | `geometry_msgs/msg/TwistStamped` | linear velocity only; published only when the tracker sets `velocity` (its `kf` filter) |
| tf `ips_frd` -> `cube_<id>` | on `/tf` | same pose as `/ips/cube_<id>/pose` |

Header stamps are the frame's `stamp_sec` / `stamp_nanosec`, the camera capture
time on the IPS server. Stale cubes (`alive: false`) get no derived output. The
`/ips` topics use the sensor-data QoS (best effort, keep last 5); `/tf` uses tf2's
default.

[`ros2_ws/src/ips_msgs`](ros2_ws/src/ips_msgs) holds `Vec3`, `Quat`, `Mat3`,
`MarkerDetection`, `MarkerDetections`, `CubePose` and `CubePoses`. They mirror
[`messages/custom/*.proto`](messages/custom/) with the same message names, field
names and field order.

### Frames

The `/ips/<topic>` mirror copies values unchanged, in whatever axis convention
ips_track names in `CubePoses.frame`: `RDF` (the board frame, x right, y down,
z forward, metres; also what an empty field means), `FRD` or `FRU`, chosen in
ips_track's `output_frame.yaml`. ips_track relabels world and cube body with the
same axis swap, so all three are the same geometry under different axis names.

The derived pose, velocity and tf are always **FRD**, PX4's convention, in the
frame `ips_frd`: world x forward (board -y), y right (board +x), z down (board
+z); cube body x out the front face, y out the right face, z out the bottom
face. Each message is relabelled from the convention its `frame` field names:

| `CubePoses.frame` | position, velocity | quaternion (x, y, z, w) |
|---|---|---|
| `FRD` | unchanged | unchanged |
| `FRU` (x forward, y right, z up) | `(x, y, -z)` | `(-x, -y, z, w)` |
| `RDF` or empty (board frame) | `(-y, x, z)` | `(-y, x, z, w)` |

The bridge logs the label when it first arrives and whenever it changes. A
message with any other label gets no derived output (counted as `unknown frame`
in the 5 s summary) and a warning. See
[`frames.py`](ros2_ws/src/ips_ros2_bridge/ips_ros2_bridge/frames.py) and
[`PX4_FRAMES.md`](ros2_ws/src/ips_ros2_bridge/PX4_FRAMES.md).

## Check the topics

From a second container of the same image. It shares the host network, so it sees
the bridge's topics; give it the same `ROS_DOMAIN_ID`.

```bash
docker compose run --rm --entrypoint bash onboard -c \
  'source /opt/ros/jazzy/setup.bash && source /app/ros2_ws/install/setup.bash &&
   ros2 topic list | grep /ips'
docker compose run --rm --entrypoint bash onboard -c \
  'source /opt/ros/jazzy/setup.bash && source /app/ros2_ws/install/setup.bash &&
   ros2 topic echo --qos-reliability best_effort /ips/cube_poses'
```

From a ROS 2 Jazzy install on the host or the LAN:

- Use the same `ROS_DOMAIN_ID` as the bridge.
- Subscribe best effort (`--qos-reliability best_effort`, or
  `qos_profile_sensor_data` in code). A reliable subscriber receives nothing.
- The `geometry_msgs` topics and `/tf` work as they are. The `ips_msgs` topics need
  `ips_msgs` built and sourced on the reader's side:

  ```bash
  cd ros2_ws && colcon build --packages-select ips_msgs && source install/setup.bash
  ros2 topic echo --qos-reliability best_effort /ips/cube_poses
  ```

- `ipc: host` lets Fast DDS use shared memory between the container and host
  processes. A reader in another container needs `network_mode: host` and
  `ipc: host` too, or `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` on both sides.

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
        subgraph bridge["container ips_ros2_bridge (host network, host IPC)"]
            zsub["Zenoh subscriber"] --> dec["protobuf decode<br/>(/app/gen)"]
            dec --> conv["field copy into ips_msgs"]
            conv --> pubs["rclpy publishers"]
        end
        pubs -- "DDS, ROS_DOMAIN_ID" --> topics["/ips/&lt;topic&gt;[/&lt;instance&gt;]<br/>/ips/cube_&lt;id&gt;/pose, velocity<br/>/tf"]
        topics --> nodes["ROS 2 nodes"]
    end
```

```
┌─ IPS server (ws-ips) ───────────┐       ┌─ companion computer (Jetson / Raspberry Pi) ──┐
│                                 │       │ container ips_ros2_bridge, host network + IPC │
│ Zenoh router ───────────────────┼─LAN──▶│  Zenoh subscriber <device>/ws_ips/*/zenoh/*   │
│   ▲                ▲            │ Zenoh │        │ protobuf, typed by the wire tag      │
│   │ markers        │ cube_poses │       │        ▼                                      │
│ ips_detect-sbNN ─▶ ips_track    │       │  decode (/app/gen) ─▶ copy into ips_msgs      │
│   ▲                             │       │        │                                      │
│   │ images (iceoryx2,           │       │        ▼                                      │
│   │ not bridged)                │       │  rclpy publishers (DDS, ROS_DOMAIN_ID)        │
│ cameras                         │       │   /ips/<topic>[/<instance>]  ips_msgs         │
│                                 │       │   /ips/cube_<id>/pose        PoseStamped      │
│                                 │       │   /ips/cube_<id>/velocity    TwistStamped     │
│                                 │       │   /tf  ips_frd -> cube_<id>                   │
└─────────────────────────────────┘       └───────────────────────────────────────────────┘
```

Camera images stay on the IPS server. ws-ips moves them over iceoryx2 (shared
memory), which never crosses the LAN.

| Path | Contents |
|---|---|
| [`compose.yaml`](compose.yaml) | service `onboard` (bridge, `ips_to_px4` and the agent, started by the launch file), image `ips_ros2_bridge:latest`, build context `.` |
| [`Dockerfile`](Dockerfile) | stage `deps`: pip packages and the protobuf modules; stage `px4msgs`: colcon build of `px4_msgs`; final stage: that install plus a colcon build of the other packages |
| [`entrypoint.sh`](entrypoint.sh) | sources ROS 2 and the workspace, execs the bridge (no arguments, or flags) or the given command |
| [`flash.sh`](flash.sh) | flashes the PX4 fork onto the FMU and restarts `onboard` (see [Flash the FMU](#flash-the-fmu)) |
| [`messages/custom/`](messages/custom/) | `CubePoses.proto`, `MarkerDetections.proto`, verbatim from ws-ips |
| [`ros2_ws/src/ips_msgs`](ros2_ws/src/ips_msgs) | ament_cmake: the ROS 2 mirrors of the protobuf messages |
| [`ros2_ws/src/ips_ros2_bridge`](ros2_ws/src/ips_ros2_bridge) | ament_python: the bridge (`zenoh_io`, `convert`, `frames`, `node`) and its tests |
| [`ros2_ws/src/px4_msgs`](ros2_ws/src/px4_msgs) | ament_cmake: PX4's messages, `msg/` copied from the PX4 fork (see [PX4 link](#px4-link)) |
| [`ros2_ws/src/ips_px4_link`](ros2_ws/src/ips_px4_link) | ament_python: the node `ips_to_px4` (`convert`, `node`), the launch file `onboard.launch.py` and its tests |

In the image, `/app/gen` holds the protobuf Python modules (every `.proto` under
`messages/`, include root `messages/`, so `custom/CubePoses.proto` becomes
`custom.CubePoses_pb2`), and `/app/ros2_ws/install` holds all four packages.
`PYTHONPATH` contains `/app/gen`. The `deps` stage adds `python3-pip`,
`eclipse-zenoh==1.10.1` (works with the server's 1.9.0 router), `protobuf==5.29.*`
and `grpcio-tools==1.71.*`, the last line whose generated code the protobuf 5.x
runtime accepts. The container runs as the base image's user `ubuntu`.

## Tests

The tests cover the protobuf -> `ips_msgs` copy and the RDF / FRU / FRD -> FRD relabelling. They
need the compiled protos and `ips_msgs`, so they run in the image, which holds
`ros2_ws/src` as of the last build:

```bash
docker compose build
docker run --rm --network none --entrypoint bash ips_ros2_bridge:latest -c \
  'source /opt/ros/jazzy/setup.bash && source /app/ros2_ws/install/setup.bash &&
   python3 -m pytest -q -p no:cacheprovider /app/ros2_ws/src/ips_ros2_bridge/test'
```

The `ips_px4_link` tests cover the `VehicleOdometry`
field values: position, the quaternion reorder and normalisation, and when
velocity is filled or NaN. They need no ROS (plain `pytest` in
`ros2_ws/src/ips_px4_link` runs them too):

```bash
docker run --rm --network none --entrypoint bash ips_ros2_bridge:latest -c \
  'source /opt/ros/jazzy/setup.bash && source /app/ros2_ws/install/setup.bash &&
   python3 -m pytest -q -p no:cacheprovider /app/ros2_ws/src/ips_px4_link/test'
```

Both packages at once, in the running container:

```bash
docker compose exec onboard /app/entrypoint.sh bash -c \
  'cd /app/ros2_ws/src && python3 -m pytest -q -p no:cacheprovider ips_px4_link ips_ros2_bridge'
```

## Update the messages when ws-ips changes

1. Copy the changed `.proto` files from ws-ips `messages/custom/` into
   [`messages/custom/`](messages/custom/).
2. Mirror the change in [`ros2_ws/src/ips_msgs/msg/`](ros2_ws/src/ips_msgs/msg):
   same message names, field names and field order. List a new message in
   `ips_msgs/CMakeLists.txt`. Types map as `double` -> `float64`, `float` ->
   `float32`, `repeated T` -> `T[]`, `bytes` -> `uint8[]`, a message -> its mirror;
   integer types, `bool` and `string` keep their names.
3. `docker compose build`. The `deps` stage recompiles every `.proto` under
   `messages/`.

A new ws-ips topic with an existing type needs no change: the wildcard subscriber
picks it up and the topic appears under `/ips`.

## Troubleshooting

- **No `/ips` topics, and the log shows `last 5 s: no samples on ...`.** The bridge
  receives no Zenoh data. Multicast scouting must reach the IPS server (same
  subnet, multicast not filtered); otherwise set
  `ZENOH_CONNECT=tcp/<server-ip>:7447`. If `--device` or `IPS_DEVICE` is set, try
  without it.
- **The topics are listed but a host subscriber prints nothing.** Subscribe best
  effort, use the bridge's `ROS_DOMAIN_ID`, and build `ips_msgs` for the custom
  types (see [Check the topics](#check-the-topics)).
- **`cannot convert a sample` or `skipping samples tagged ...` warnings.**
  `messages/custom/*.proto` or `ips_msgs` no longer match ws-ips; see
  [Update the messages](#update-the-messages-when-ws-ips-changes).
- **`exec format error` on build or start.** The base image is aarch64; build on
  the Jetson or Raspberry Pi, not on an x86_64 host.

## PX4 link

`docker compose up -d` starts one container, `onboard`, whose command is
`ros2 launch ips_px4_link onboard.launch.py`
([`ros2_ws/src/ips_px4_link/launch/onboard.launch.py`](ros2_ws/src/ips_px4_link/launch/onboard.launch.py)).
The launch file runs three programs side by side. Together they send the
tracked cube's position and orientation (and, if enabled, its velocity) to the
PX4 flight controller over the USB cable, and bring PX4's topics back into
ROS 2. Whether PX4's estimator EKF2 fuses them is decided on the PX4 side, by
the `FUSE_IPS` and `FUSE_HFLOW` switches of the firmware's boot profile
`rc.ubicoders_ips` (switches `IPS`, `HFLOW`, `FUSE_IPS`, `FUSE_HFLOW`; fusion
cases 0 none, 1 IPS, 2 H-Flow, 3 both; see
[`diagram.md`](diagram.md) sections 4 and 5 and
[`../PX4-Autopilot/notes/ubicoders_ips/README.md`](../PX4-Autopilot/notes/ubicoders_ips/README.md)).

| Process | Runs | In | Out |
|---|---|---|---|
| `ips_bridge` | the bridge | Zenoh (ws-ips) | `/ips/cube_<id>/pose` in `ips_frd` (FRD) |
| `ips_to_px4` | node `ips_to_px4` of `ips_px4_link` | `/ips/cube_<IPS_CUBE_ID>/pose`, `/ips/cube_<IPS_CUBE_ID>/velocity` | `/fmu/in/vehicle_visual_odometry` |
| `agent` | `MicroXRCEAgent serial --dev /dev/ttyACM0 -b 921600` | `/fmu/in/*` topics, the FMU's USB serial port | the FMU's USB serial port, `/fmu/out/*` topics |

```bash
docker compose up -d                          # the container, all three processes
docker compose ps
docker compose logs -f                        # lines are prefixed [ips_bridge-1], [ips_to_px4-2], [agent-3]
docker compose stop                           # Ctrl+C equivalent: ros2 launch stops all three
docker compose exec onboard /app/entrypoint.sh \
  ros2 launch ips_px4_link onboard.launch.py --show-args   # launch arguments
```

- **`agent`** is respawned by the launch file (2 s delay) if it exits, e.g.
  when the port goes away (FMU unplugged or rebooting). While the FMU still
  runs MAVLink on USB (firmware without the client started on USB), the agent
  keeps running but no session is created. It holds `/dev/ttyACM0` open.

  ```bash
  docker compose exec onboard pkill -INT -x MicroXRCEAgent   # restart only the agent (respawns in 2 s)
  ```
- **`ips_to_px4`** forwards one cube. The launch argument `cube_id` defaults to
  `IPS_CUBE_ID` (set in [`.env`](.env) for this drone; unset: `0`). To forward
  another cube once:

  ```bash
  docker compose run --rm onboard ros2 launch ips_px4_link onboard.launch.py cube_id:=3
  ```

  Two more parameters, each defaulting to an environment variable (`0` / `1`)
  passed through by [`compose.yaml`](compose.yaml):

  | Parameter | Environment | Default | Effect |
  |---|---|---|---|
  | `send_orientation` | `IPS_SEND_ORIENTATION` | true | `q` from the pose's orientation; false: `q[0]` NaN |
  | `send_velocity` | `IPS_SEND_VELOCITY` | false | `velocity` from `/ips/cube_<id>/velocity`; false: NaN |

  ```bash
  IPS_SEND_VELOCITY=1 docker compose up -d      # recreate with velocity on
  docker compose up -d                          # back to the defaults (unset in the shell and .env)
  ```

  The pose triggers the output: one `VehicleOdometry` per pose. The latest
  velocity sample is attached while it is less than 0.2 s old (reception
  time); the bridge publishes velocity only when the tracker's `kf` filter is
  on, so with another filter the velocity stays NaN even with
  `send_velocity` true.

  It logs its settings at start, a line on the first pose (with `q`) and on
  the first velocity, a count every 5 s (with how many carried a velocity), and
  warns every 5 s while no pose arrives. It also warns once if the pose's frame
  is not `ips_frd`, i.e. the bridge is an older version, and once if an
  orientation is not a usable quaternion (sent as `q[0]` NaN).

### VehicleOdometry as sent

One `px4_msgs/msg/VehicleOdometry` per incoming pose, on
`/fmu/in/vehicle_visual_odometry` (PX4's uORB topic `vehicle_visual_odometry`):

| Field | Value |
|---|---|
| `timestamp`, `timestamp_sample` | ROS time at reception, microseconds. The client's time sync (`UXRCE_DDS_SYNCT`, default on) converts it to PX4 time. |
| `pose_frame` | `POSE_FRAME_NED` (1) |
| `position` | the FRD position unchanged: FRD and NED share their axes, with FRD forward taken as north |
| `q` | `send_orientation` true: the pose's quaternion (x, y, z, w) reordered to (w, x, y, z) and normalised; false, or a zero / non-finite quaternion: `[NaN, 0, 0, 0]` |
| `orientation_variance` | `0.01` rad² per axis when `q` is sent (a 0.1 rad 1-sigma placeholder, `convert.ORIENTATION_VARIANCE`), else NaN |
| `velocity_frame` | `VELOCITY_FRAME_NED` (1) |
| `velocity` | `send_velocity` true and a velocity sample less than 0.2 s old: its linear part unchanged (FRD = NED); else NaN |
| `velocity_variance` | `0.01` (m/s)² per axis when `velocity` is sent (`convert.VELOCITY_VARIANCE`), else NaN |
| `angular_velocity`, `position_variance` | NaN |
| `reset_counter`, `quality` | 0 |

EKF2 treats the variances as a lower bound set by `EKF2_EVA_NOISE` and
`EKF2_EVV_NOISE` (or ignores them with `EKF2_EV_NOISE_MD` 1, which is what the
PX4 boot profile sets).

No rotation is applied anywhere in `ips_to_px4`. The bridge's world `ips_frd`
is PX4's NED by convention (x forward = north, y right = east, z down), and
the cube body is relabelled to FRD (x out the front face, y out the right
face, z out the bottom face), PX4's body frame. The bridge's quaternion
therefore already is PX4's `q`, the Hamiltonian rotation body FRD -> reference
NED; only the storage order differs. A cube at rest flat on the floor with its
front face toward the board's forward axis gives `q = [1, 0, 0, 0]`; yawed
90 deg to the right, `[0.7071, 0, 0, 0.7071]`. This holds as long as the cube
is mounted front face to the nose and bottom face down; any other mounting
needs a fixed rotation that is not implemented.

With the bridge's relabelling to FRD, the whole chain is board -y (ws-ips
"forward") -> NED north, board +x -> NED east, board +z -> NED down. Whenever
PX4 fuses the IPS (cases 1 and 3), its boot profile also fuses the IPS yaw
(`EKF2_EV_CTRL 11`: position, height, yaw) and turns the magnetometer off
(`EKF2_MAG_TYPE 5`), so north is simply the board's forward axis and nothing
needs rotating. (In case 2, H-Flow only, the IPS is not fused and PX4's north
is magnetic north.)

The position sent is the cube centre, not the FMU's: the cube sits about
20 cm above the FMU. Nothing in this repo corrects for that. It is a PX4
parameter set by the boot profile, `EKF2_EV_POS_Z = -0.20` (cube position
relative to the FMU in body FRD, z down, with `EKF2_EV_POS_X` and `_Y` at 0),
a placeholder until measured; EKF2 then rotates that lever arm by its own
attitude on every sample, which a constant offset in the bridge could not do
once the drone banks.

### Topics

- **`/fmu/in/*`** go from ROS 2 into PX4. Only `/fmu/in/vehicle_visual_odometry`
  is published here.
- **`/fmu/out/*`** come out of PX4, as listed under `publications:` in the
  firmware's `src/modules/uxrce_dds_client/dds_topics.yaml`. The fork's
  firmware adds `/fmu/out/ubicoders_ips_debug` (`px4_msgs/msg/UbicodersIpsDebug`): in five blocks,
  the IPS pose PX4 received (`ips_*`), the raw H-Flow values, and EKF2's
  `vehicle_local_position` in the block of the live fusion case, plus
  `ekf2_case` (0 none, 1 IPS, 2 H-Flow, 3 both, from EKF2's own flags) and the
  `cs_*` flags. It is published on every IPS sample and at 10 Hz when none
  arrives ([`diagram.md`](diagram.md) section 6).
- A message with `MESSAGE_VERSION` > 0 gets a `_v<N>` suffix on its DDS topic
  name (`/fmu/out/<topic>_v<N>`). `VehicleOdometry` and `UbicodersIpsDebug` have
  version 0, so their names carry no suffix.
- The client's DDS domain is the FMU parameter `UXRCE_DDS_DOM_ID` (default 0),
  not `ROS_DOMAIN_ID`. Keep the two equal.

**QoS.** PX4's topics are best effort. A subscriber that asks for reliable
delivery, the ROS 2 default, receives nothing, so always subscribe with
`--qos-reliability best_effort` (`qos_profile_sensor_data` in code).
`ips_to_px4` uses that QoS on both sides.

### Check the PX4 topics

From inside the running container (the entrypoint sources ROS 2 and the
workspace, then runs the command):

```bash
docker compose exec onboard /app/entrypoint.sh ros2 topic list
docker compose exec onboard /app/entrypoint.sh \
  ros2 topic echo --qos-reliability best_effort /fmu/out/ubicoders_ips_debug
docker compose exec onboard /app/entrypoint.sh \
  ros2 topic hz --qos-reliability best_effort /fmu/out/ubicoders_ips_debug
docker compose exec onboard /app/entrypoint.sh \
  ros2 topic echo --qos-reliability best_effort /fmu/out/estimator_status_flags
docker compose exec onboard /app/entrypoint.sh ros2 interface show px4_msgs/msg/UbicodersIpsDebug
```

`ips_seq` rising means PX4 receives the poses, and `ips_position`, `ips_q`
and `ips_velocity` should match `/fmu/in/vehicle_visual_odometry`;
`ekf2_case` should match the boot profile's case:

```bash
docker compose exec onboard /app/entrypoint.sh ros2 topic echo --once \
  --qos-reliability best_effort /fmu/in/vehicle_visual_odometry px4_msgs/msg/VehicleOdometry
```

Naming the type avoids `Could not determine the type for the passed topic`
when `ros2 topic echo` starts before discovery has seen the publisher. The
per-case checks with expected numbers are in
[`../PX4-Autopilot/notes/ubicoders_ips/BENCH.md`](../PX4-Autopilot/notes/ubicoders_ips/BENCH.md).

### Flash the FMU

The FMU still runs an older firmware until this has been run once.
[`flash.sh`](flash.sh) builds the PX4 fork (`/home/el/Github/PX4-Autopilot`,
target `px4_fmu-v5_default`) in that repo's dev container and uploads it over
the FMU's USB port, which the agent has to give up first. The firmware's boot
switches (`IPS`, `HFLOW`, `FUSE_IPS`, `FUSE_HFLOW` at the top of
`ROMFS/px4fmu_common/init.d/rc.ubicoders_ips`) are part of the image, so a
switch change is an edit there followed by `./flash.sh`:

```bash
./flash.sh                # reboot the FMU into its bootloader over ROS 2, stop, flash, start
./flash.sh --no-reboot    # the same without the ROS 2 reboot (no uXRCE-DDS session, e.g. MAVLink firmware)
```

1. If `onboard` is running and `/fmu/out/*` topics are visible, it publishes
   `VehicleCommand` 246 (`VEHICLE_CMD_PREFLIGHT_REBOOT_SHUTDOWN`) with
   `param1` 3 on `/fmu/in/vehicle_command`: reboot into the bootloader and stay
   there. PX4 refuses it while armed. Otherwise this step is skipped.
2. `docker compose stop`: the agent releases `/dev/ttyACM0`.
3. `docker compose run --rm px4 make px4_fmu-v5_default upload` in the PX4
   repo. If the uploader keeps printing `attempting reboot`, it cannot reach
   the bootloader (the uXRCE-DDS firmware does not answer the MAVLink reboot it
   sends): unplug the FMU's USB cable and plug it back in, and it catches the
   bootloader during power-up.
4. `docker compose up -d` here.
5. It prints the command to echo `/fmu/out/ubicoders_ips_debug`.

If the build or upload fails, the script stops with `onboard` stopped and says
how to start it again.

### px4_msgs

[`ros2_ws/src/px4_msgs`](ros2_ws/src/px4_msgs) is the upstream `px4_msgs`
package (its `CMakeLists.txt`, `package.xml`, `LICENSE` and `README.md`, as in
the base image's `/home/ubuntu/robot_ws/src/px4_msgs`). Its `msg/` holds every
`.msg` of the PX4 fork's `msg/` and `msg/versioned/`, flat, byte for byte, and
`srv/` holds the fork's `srv/`. `CMakeLists.txt` globs `msg/*.msg` and
`srv/*.srv`, so a new file needs no edit there. The definitions must match the
firmware byte for byte: both ends serialise by them, and any difference garbles
or drops the topic. After the fork's messages change:

```bash
cp ../PX4-Autopilot/msg/*.msg ../PX4-Autopilot/msg/versioned/*.msg ros2_ws/src/px4_msgs/msg/
cp ../PX4-Autopilot/srv/*.srv ros2_ws/src/px4_msgs/srv/
docker compose build        # px4_msgs is its own stage: 10 to 30 minutes on the Jetson
```

A file removed from the fork has to be deleted from `msg/` by hand. The
`px4msgs` build stage only reruns when `ros2_ws/src/px4_msgs` changes.

### Troubleshooting the PX4 link

- **Agent log shows no session.** The FMU is not running the client on USB
  (the older firmware, or a build with `IPS 0`): flash the fork's firmware with
  `./flash.sh --no-reboot` (see [Flash the FMU](#flash-the-fmu) and
  [`../PX4-Autopilot/notes/ubicoders_ips/README.md`](../PX4-Autopilot/notes/ubicoders_ips/README.md);
  with `IPS 1` its `rc.ubicoders_ips` boot profile starts the client and
  `ubicoders_ips_debug` and forces `SYS_USB_AUTO` to 0, no SD card or console needed).
  Check `ls /dev/ttyACM*`.
- **The agent restarts over and over.** `/dev/ttyACM0` is missing (FMU not
  connected) or held by another program.
- **`ips_to_px4` warns `no pose`.** Check
  `ros2 topic echo --qos-reliability best_effort /ips/cube_<id>/pose`, the
  `IPS_CUBE_ID`, and that the IPS marks the cube alive.
- **`unknown type px4_msgs/msg/UbicodersIpsDebug`.** The image predates the message:
  update `px4_msgs` (above) and rebuild, and source `/app/ros2_ws/install`.
- **`/fmu/out/ubicoders_ips_debug` is listed but prints garbage or nothing.** The
  firmware's `UbicodersIpsDebug.msg` differs from `ros2_ws/src/px4_msgs/msg/UbicodersIpsDebug.msg`,
  for example while the FMU still runs the older firmware: run `./flash.sh`.
- **`ekf2_case` stays 0 although the boot profile fuses the IPS.** EKF2 has no
  heading: with the magnetometer off it needs the IPS yaw, so `ips_q` must not
  be NaN (keep `IPS_SEND_ORIENTATION` unset or `1`). More in
  [`diagram.md`](diagram.md) section 10.
