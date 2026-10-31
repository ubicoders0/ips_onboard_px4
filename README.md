# ips_ros2_bridge

Republishes the [ws-ips](https://github.com/ubicoders/ws-ips) indoor positioning
system's Zenoh topics as native ROS 2 Jazzy messages. It subscribes to every
protobuf topic the IPS server publishes over Zenoh (fused cube poses, per-camera
marker detections), converts each frame to an `ips_msgs` message, and publishes it
under `/ips`. For each tracked cube it also publishes a `PoseStamped`, a
`TwistStamped` and a tf frame. It runs in a Docker container on the vehicle's
companion computer (Jetson or Raspberry Pi, aarch64) next to the PX4 flight
controller, and publishes nothing back to the IPS server.

This branch (`ros2`) is a plain ROS 2 project. The swarmbotix (`sb`) workspace and
the Rust `cube_poses_printer` live on `main`.

## Quick start

```bash
docker compose build
docker compose run --rm bridge --device elcom      # Ctrl+C stops it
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
docker compose run --rm bridge                         # any device; Ctrl+C stops it
docker compose run --rm bridge --device elcom --enu    # flags go after the service name
docker compose run --rm bridge --help                  # all flags and environment variables
docker compose up                                      # as a service: no flags, use the variables below
docker compose down --remove-orphans                   # remove what `up` (or an interrupted `run`) left
```

| Flag | Meaning |
|---|---|
| `--device <dev>` | `<device>` segment of the ws-ips keys, i.e. the IPS host's sb `device:` name. Wins over `IPS_DEVICE`. Default `*`, any device. |
| `--enu` | Publish the derived pose, velocity and tf in `ips_enu` instead of `ips_world` (see [Frames](#frames)). |
| `--id <id>` | Optional. Names the node `ips_bridge_<id>` instead of `ips_bridge`. |

Arguments after the service name reach [`entrypoint.sh`](entrypoint.sh). It sources
ROS 2 and `/app/ros2_ws/install`, then execs the `bridge` executable of the
`ips_ros2_bridge` package (`ros2 run ips_ros2_bridge bridge` and
`python3 -m ips_ros2_bridge` run the same code). It execs the executable directly
rather than through `ros2 run` so that SIGINT and SIGTERM (Ctrl+C, `docker stop`,
`docker compose down`) reach the bridge, which then closes its Zenoh session and
shuts down cleanly.

### Environment

[`compose.yaml`](compose.yaml) passes these variables through by name. A variable
that is unset on the host stays unset in the container, so the default applies.

| Variable | Meaning | Default |
|---|---|---|
| `IPS_DEVICE` | Device segment when `--device` is not given. | `*` (any device) |
| `ZENOH_CONNECT` | Comma-separated Zenoh endpoints, e.g. `tcp/192.168.1.10:7447` (the ws-ips router). When set, the bridge runs as a Zenoh client of them instead of scouting by multicast. | unset (peer, multicast scouting) |
| `ROS_DOMAIN_ID` | ROS 2 domain of the `/ips` topics. Use the same value on every reader. | `0` |

```bash
IPS_DEVICE=elcom ZENOH_CONNECT=tcp/192.168.1.10:7447 ROS_DOMAIN_ID=3 docker compose up
```

The service uses `network_mode: host` (Zenoh scouting and DDS discovery on the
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
| tf `ips_world` -> `cube_<id>` | on `/tf` | same pose as `/ips/cube_<id>/pose` |

Header stamps are the frame's `stamp_sec` / `stamp_nanosec`, the camera capture
time on the IPS server. Stale cubes (`alive: false`) get no derived output. The
`/ips` topics use the sensor-data QoS (best effort, keep last 5); `/tf` uses tf2's
default.

[`ros2_ws/src/ips_msgs`](ros2_ws/src/ips_msgs) holds `Vec3`, `Quat`, `Mat3`,
`MarkerDetection`, `MarkerDetections`, `CubePose` and `CubePoses`. They mirror
[`messages/custom/*.proto`](messages/custom/) with the same message names, field
names and field order.

### Frames

The `/ips/<topic>` mirror copies values unchanged, in the IPS world frame: RDF
(x right, y down, z forward, metres). The derived pose, velocity and tf use the
frame id `ips_world`, which is the same frame. With `--enu` they are rotated into
`ips_enu` (x east = IPS forward, y north = IPS left, z up):

```
p_enu = (z, -x, -y)            for p_rdf = (x, y, z)
q_enu = (-0.5, 0.5, -0.5, 0.5) * q_rdf      quaternions as (x, y, z, w)
```

Only the world frame changes. The cube body frame stays as defined in
`CubePoses.proto`, and `/ips/cube_poses` stays in RDF either way.

## Check the topics

From a second container of the same image. It shares the host network, so it sees
the bridge's topics; give it the same `ROS_DOMAIN_ID`.

```bash
docker compose run --rm --entrypoint bash bridge -c \
  'source /opt/ros/jazzy/setup.bash && source /app/ros2_ws/install/setup.bash &&
   ros2 topic list | grep /ips'
docker compose run --rm --entrypoint bash bridge -c \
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
│                                 │       │   /tf  ips_world -> cube_<id>                 │
└─────────────────────────────────┘       └───────────────────────────────────────────────┘
```

Camera images stay on the IPS server. ws-ips moves them over iceoryx2 (shared
memory), which never crosses the LAN.

| Path | Contents |
|---|---|
| [`compose.yaml`](compose.yaml) | service `bridge`, image `ips_ros2_bridge:latest`, build context `.` |
| [`Dockerfile`](Dockerfile) | stage `deps`: pip packages and the protobuf modules; final stage: colcon build of `ros2_ws/src` |
| [`entrypoint.sh`](entrypoint.sh) | sources ROS 2 and the workspace, execs the bridge |
| [`messages/custom/`](messages/custom/) | `CubePoses.proto`, `MarkerDetections.proto`, verbatim from ws-ips |
| [`ros2_ws/src/ips_msgs`](ros2_ws/src/ips_msgs) | ament_cmake: the ROS 2 mirrors of the protobuf messages |
| [`ros2_ws/src/ips_ros2_bridge`](ros2_ws/src/ips_ros2_bridge) | ament_python: the bridge (`zenoh_io`, `convert`, `frames`, `node`) and its tests |

In the image, `/app/gen` holds the protobuf Python modules (every `.proto` under
`messages/`, include root `messages/`, so `custom/CubePoses.proto` becomes
`custom.CubePoses_pb2`), and `/app/ros2_ws/install` holds both packages.
`PYTHONPATH` contains `/app/gen`. The `deps` stage adds `python3-pip`,
`eclipse-zenoh==1.10.1` (works with the server's 1.9.0 router), `protobuf==5.29.*`
and `grpcio-tools==1.71.*`, the last line whose generated code the protobuf 5.x
runtime accepts. The container runs as the base image's user `ubuntu`.

## Tests

The tests cover the protobuf -> `ips_msgs` copy and the RDF -> ENU rotation. They
need the compiled protos and `ips_msgs`, so they run in the image, which holds
`ros2_ws/src` as of the last build:

```bash
docker compose build
docker run --rm --network none --entrypoint bash ips_ros2_bridge:latest -c \
  'source /opt/ros/jazzy/setup.bash && source /app/ros2_ws/install/setup.bash &&
   python3 -m pytest -q -p no:cacheprovider /app/ros2_ws/src/ips_ros2_bridge/test'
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

## Next step: PX4 (not implemented)

The bridge does not talk to PX4 yet. The next step is to send each cube's pose to
the flight controller as `px4_msgs/msg/VehicleOdometry` on
`/fmu/in/vehicle_visual_odometry` through the uXRCE-DDS agent, converted to PX4's
NED / FRD frames. The base image already contains `MicroXRCEAgent`
(`/usr/local/bin`) and a built `px4_msgs` workspace (`/home/ubuntu/robot_ws`).
