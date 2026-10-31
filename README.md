# ips_ros1_bridge

Republishes the [ws-ips](https://github.com/ubicoders/ws-ips) indoor positioning
system's Zenoh topics as native ROS 1 Noetic messages. It subscribes to every
protobuf topic the IPS server publishes over Zenoh (fused cube poses, per-camera
marker detections), converts each frame to an `ips_msgs` message, and publishes it
under `/ips`. For each tracked cube it also publishes a `PoseStamped`, a
`TwistStamped` and a tf frame. It runs in a Docker container on the vehicle's
companion computer (Jetson or Raspberry Pi, aarch64) next to the PX4 flight
controller, and publishes nothing back to the IPS server.

This branch (`ros1`) is a plain ROS 1 project: a Docker Compose file at the root
and a catkin workspace in `catkin_ws/`. The swarmbotix (`sb`) workspace and the
Rust `cube_poses_printer` live on `main`; the ROS 2 Jazzy bridge is on `ros2`.

## Quick start

```bash
docker compose build
docker compose run --rm bridge --device elcom      # Ctrl+C stops it
```

## Prerequisites

- An aarch64 host with Docker Engine and the compose plugin (`docker compose`),
  usable by your user without `sudo`. The host does not need ROS.
- The base image `ubicoders/ros1:noetic_mavros_aarch64`: ROS 1 Noetic on Ubuntu
  20.04 (Python 3.8), aarch64 only, with mavros. `docker compose build` pulls it
  (about 3 GB) if it is not already local.
- The ws-ips pipeline running on the IPS server and reachable over Zenoh: either on
  the same LAN with multicast scouting (the default), or through its Zenoh router
  via `ZENOH_CONNECT`.

## Build and run

From the repository root:

```bash
docker compose build                                   # after any change to messages/ or catkin_ws/
docker compose run --rm bridge                         # any device; Ctrl+C stops it
docker compose run --rm bridge --device elcom --enu    # flags go after the service name
docker compose run --rm bridge --help                  # all flags
docker compose up -d                                   # in the background: no flags, use the variables below
docker compose logs -f                                 # follow its output
docker compose down --remove-orphans                   # stop it; also removes what an interrupted `run` left
```

| Flag | Meaning |
|---|---|
| `--device <dev>` | `<device>` segment of the ws-ips keys, i.e. the IPS host's sb `device:` name. Wins over `IPS_DEVICE`. Default `*`, any device. |
| `--enu` | Publish the derived pose, velocity and tf in `ips_enu` instead of `ips_world` (see [Frames](#frames)). |
| `--id <id>` | Optional. Names the node `ips_bridge_<id>` instead of `ips_bridge`. |

Arguments after the service name reach [`entrypoint.sh`](entrypoint.sh). It sources
ROS Noetic and `/app/catkin_ws/devel`, makes sure a ROS master answers
([roscore](#roscore)), then runs `rosrun ips_ros1_bridge bridge` with the arguments.
rosrun execs the script, so the bridge process itself receives SIGINT and SIGTERM
(Ctrl+C, `docker stop`, `docker compose down`), directly or forwarded by the
entrypoint when it runs its own roscore. The bridge then closes its Zenoh session
and the container exits 0. `python3 -m ips_ros1_bridge` runs the same code.

### roscore

The entrypoint asks `ROS_MASTER_URI` (default `http://localhost:11311`) for a
master before it starts the bridge.

- **A master answers** (for example the `roscore` that mavros runs with on the
  host): the bridge uses it. The container never starts or stops a master.
- **No master answers**: the entrypoint starts `roscore -p <port of ROS_MASTER_URI>`
  inside the container, waits up to 30 s for it, and logs it to `/tmp/roscore.log`
  in the container. With `network_mode: host` this master is reachable from the
  host and the LAN. When the bridge exits or the container is stopped, the
  entrypoint stops the bridge, then this roscore, and exits with the bridge's
  status.

Start mavros (or anything else that owns the master) first if it should outlive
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
| `ROS_MASTER_URI` | The master to publish to. If nothing answers there, the container starts its own `roscore` on that port. | `http://localhost:11311` |
| `ROS_IP`, `ROS_HOSTNAME` | How this machine's ROS nodes advertise themselves. Set `ROS_IP` to the companion's LAN IP when ROS nodes on another machine read `/ips`; they cannot reach a hostname they cannot resolve. | unset |

```bash
IPS_DEVICE=elcom ZENOH_CONNECT=tcp/192.168.1.10:7447 ROS_IP=<companion-ip> docker compose up -d
```

The service uses `network_mode: host` (Zenoh scouting, the ROS master and TCPROS
on the host's interfaces) and `init: true` (an init process forwards signals to
the entrypoint).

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

Derived from each `CubePoses` frame, for every cube with `alive: true`:

| ROS 1 output | Type | Contents |
|---|---|---|
| `/ips/cube_<id>/pose` | `geometry_msgs/PoseStamped` | cube centre and orientation |
| `/ips/cube_<id>/velocity` | `geometry_msgs/TwistStamped` | linear velocity only; published only when the tracker sets `velocity` (its `kf` filter) |
| tf `ips_world` -> `cube_<id>` | on `/tf` | same pose as `/ips/cube_<id>/pose` |

Header stamps are the frame's `stamp_sec` / `stamp_nanosec`, the camera capture
time on the IPS server. Stale cubes (`alive: false`) get no derived output. The
publishers use `queue_size=1` and are not latched. Every 5 s the bridge logs how
many messages it published per topic.

[`catkin_ws/src/ips_msgs`](catkin_ws/src/ips_msgs) holds `Vec3`, `Quat`, `Mat3`,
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

Inside the running container. `exec` skips the entrypoint, so source the workspace
yourself:

```bash
docker compose up -d
docker compose exec bridge bash

# in the container
source /opt/ros/noetic/setup.bash && source /app/catkin_ws/devel/setup.bash
rostopic list | grep /ips
rostopic echo /ips/cube_poses
rostopic hz /ips/cube_1/pose               # about 90 Hz from the live IPS server
rosrun tf tf_echo ips_world cube_1
```

Use the id of a cube that is alive (`rostopic list` shows which
`/ips/cube_<id>/pose` exist). While a `docker compose run` holds the terminal,
open a second container of the same image instead,
`docker compose run --rm --entrypoint bash bridge`. It shares the host network, so
it reaches the same master.

From a ROS 1 Noetic install outside the container, on this machine or another one:

```bash
export ROS_MASTER_URI=http://<companion-ip>:11311   # http://localhost:11311 on the companion itself
export ROS_IP=<this-machine-ip>                      # only on another machine
rostopic echo /ips/cube_1/pose                       # stock geometry_msgs: works anywhere
rosrun tf tf_echo ips_world cube_1
```

`/ips/cube_poses` and `/ips/markers/...` need `ips_msgs` on the reader's side. Build
the workspace there; `ips_ros1_bridge` is pure Python and builds without zenoh or
protobuf, and the output (`build/`, `devel/`) is git-ignored:

```bash
cd catkin_ws && catkin_make && source devel/setup.bash
rostopic echo /ips/cube_poses
```

A reader on another machine also needs the companion to run with `ROS_IP` set
([Environment](#environment)).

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
            dec --> conv["field copy into ips_msgs"]
            conv --> pubs["rospy node ips_bridge"]
        end
        pubs -.->|"registers at ROS_MASTER_URI"| master["ROS master<br/>(roscore in the container<br/>only if none answers)"]
        pubs -- "TCPROS" --> topics["/ips/&lt;topic&gt;[/&lt;instance&gt;]<br/>/ips/cube_&lt;id&gt;/pose, velocity<br/>/tf"]
        topics --> nodes["ROS 1 nodes<br/>(mavros, rviz, ...)"]
    end
```

```
┌─ IPS server (ws-ips) ───────────┐       ┌─ companion computer (Jetson / Raspberry Pi) ──┐
│                                 │       │ container ips_ros1_bridge, host network       │
│ Zenoh router ───────────────────┼─LAN──▶│  Zenoh subscriber <device>/ws_ips/*/zenoh/*   │
│   ▲                ▲            │ Zenoh │        │ protobuf, typed by the wire tag      │
│   │ markers        │ cube_poses │       │        ▼                                      │
│ ips_detect-sbNN ─▶ ips_track    │       │  decode (/app/gen) ─▶ copy into ips_msgs      │
│   ▲                             │       │        │                                      │
│   │ images (iceoryx2,           │       │        ▼                                      │
│   │ not bridged)                │       │  rospy node ips_bridge ──▶ ROS master         │
│ cameras                         │       │   /ips/<topic>[/<instance>]  ips_msgs         │
│                                 │       │   /ips/cube_<id>/pose        PoseStamped      │
│                                 │       │   /ips/cube_<id>/velocity    TwistStamped     │
│                                 │       │   /tf  ips_world -> cube_<id>                 │
│                                 │       │        │ TCPROS                               │
│                                 │       │        ▼                                      │
│                                 │       │  ROS 1 nodes (mavros, rviz, ...)              │
└─────────────────────────────────┘       └───────────────────────────────────────────────┘
```

Camera images stay on the IPS server. ws-ips moves them over iceoryx2 (shared
memory), which never crosses the LAN.

| Path | Contents |
|---|---|
| [`compose.yaml`](compose.yaml) | service `bridge`, image `ips_ros1_bridge:latest`, build context `.` |
| [`Dockerfile`](Dockerfile) | stage `deps`: pip packages and the protobuf modules; final stage: `catkin_make` of `catkin_ws/src` |
| [`entrypoint.sh`](entrypoint.sh) | sources ROS and the workspace, starts a roscore if none answers, runs the bridge through `rosrun` |
| [`messages/custom/`](messages/custom/) | `CubePoses.proto`, `MarkerDetections.proto`, verbatim from ws-ips |
| [`catkin_ws/src/ips_msgs`](catkin_ws/src/ips_msgs) | catkin message package: the ROS 1 mirrors of the protobuf messages |
| [`catkin_ws/src/ips_ros1_bridge`](catkin_ws/src/ips_ros1_bridge) | catkin Python package: `src/ips_ros1_bridge` (`zenoh_io`, `convert`, `frames`, `node`), `scripts/bridge` and the tests |

In the image, `/app/gen` holds the protobuf Python modules (every `.proto` under
`messages/`, include root `messages/`, so `custom/CubePoses.proto` becomes
`custom.CubePoses_pb2`), and `/app/catkin_ws/devel` holds both packages;
`rosrun` finds the bridge at `/app/catkin_ws/devel/lib/ips_ros1_bridge/bridge`.
`PYTHONPATH` is `/app/gen` and `PYTHONUNBUFFERED=1`, so the log shows up at once
under `docker compose logs` too. The `deps` stage upgrades pip to 24.3.1 and pins
`eclipse-zenoh==1.5.1`, `protobuf==5.29.6`, `grpcio-tools==1.70.0` (protoc 29.x)
and `pytest==8.3.5`, the last releases that support Python 3.8. The container runs
as the base image's user `ubuntu`.

## Tests

The tests cover the protobuf -> `ips_msgs` copy and the RDF -> ENU rotation. They
need the compiled protos and `ips_msgs`, but no ROS master, so they run in the
image, which holds `catkin_ws/src` as of the last build:

```bash
docker compose build
docker run --rm --network none --entrypoint bash ips_ros1_bridge:latest -c \
  'source /opt/ros/noetic/setup.bash && source /app/catkin_ws/devel/setup.bash &&
   python3 -m pytest -q -p no:cacheprovider /app/catkin_ws/src/ips_ros1_bridge/test'
```

Expected: `4 passed, 1 skipped`. The skipped test needs the `geometry_msgs`
protobuf files, which `messages/` does not hold.

## Update the messages when ws-ips changes

1. Copy the changed `.proto` files from ws-ips `messages/custom/` into
   [`messages/custom/`](messages/custom/).
2. Mirror the change in [`catkin_ws/src/ips_msgs/msg/`](catkin_ws/src/ips_msgs/msg):
   same message names, field names and field order. List a new message in
   `add_message_files` of `ips_msgs/CMakeLists.txt`. Types map as `double` ->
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

## Next step: PX4 via mavros (not implemented)

The bridge does not talk to PX4 yet. The next step is to feed one cube's pose to
mavros on `/mavros/vision_pose/pose` (`geometry_msgs/PoseStamped`), which mavros
forwards to PX4 as vision pose. mavros expects ENU and converts to PX4's NED
itself, so that starts from the `--enu` output. mavros is already in the base
image.
