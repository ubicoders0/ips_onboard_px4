# ips_onboard_px4 `main`: check the IPS stream with sb

This branch is the [swarmbotix](https://github.com/swarmbotix/sbcli) (`sb` 0.8+)
workspace used to verify, from the command line, that the IPS is publishing over
Zenoh. It holds one module, `cube_poses_printer`: a small Rust app that subscribes
to the **`custom/CubePoses`** topic that the
[ws-ips](https://github.com/ubicoders/ws-ips) tracker (`ips_track`) publishes, and
prints each frame's fused cube poses (metres / degrees, in the axis convention the
frame names). There is no ROS here and nothing goes to PX4.

The module lives under [`modules/`](modules/), in the workspace `ips_onboard` that
this repository root defines (`sb.workspace.yaml`, `sb.flow.yaml`, `messages/`).
`sb install .` registers the workspace and generates the Zenoh subscriber, `sb up`
builds the module with cargo and starts it in tmux, and `sb topic list` /
`sb topic listen` check the wire without it.

```
── frame 1294878 @ 1793569942.723309150s [FRU] — 2 cube(s), 1 alive
   cube  0: pos=[ -0.009   0.418  -0.096] m  euler=[   7.58    1.09    1.78]°  quat=[0.066 0.008 0.016 0.998]  cams=2 rms=0.0012  vel=[ 0.010 -0.020  0.000] m/s
   cube  1: stale — last fused 1793559627.762062155s
```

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

---

## How it fits together

### Runtime: where the frames come from

```mermaid
flowchart LR
    subgraph server["IPS server host (ws-ips workspace)"]
        cams["cameras"] --> det["ips_detect<br/>marker detections"]
        det --> track["ips_track<br/>fuse cube poses"]
        track -- "custom/CubePoses<br/>(protobuf)" --> router["Zenoh router"]
    end

    router == "LAN<br/>&lt;device&gt;/ws_ips/ips_track/zenoh/cube_poses" ==> sub

    subgraph client["companion computer: Jetson / Raspberry Pi (ips_onboard workspace)"]
        sub["CubePosesSubscriber<br/>swarmbotix_io/ (sb-generated)"] --> dec["prost decode<br/>types from build.rs"]
        dec --> out["print_frame()<br/>stdout"]
    end
```

```
  IPS server host                                companion computer (Jetson / Raspberry Pi)
  ┌───────────────────────────────────┐           ┌──────────────────────────────────┐
  │ cameras ─▶ ips_detect ─▶ ips_track│           │ cube_poses_printer               │
  │                             │     │  Zenoh    │                                  │
  │                             ▼     │  (LAN)    │  CubePosesSubscriber  (sb-gen)   │
  │                      Zenoh router ├──────────▶│        │ bytes                   │
  │                                   │           │        ▼                         │
  │  publishes                        │           │  prost::decode  (build.rs types) │
  │  <device>/ws_ips/ips_track/       │           │        │ CubePoses               │
  │          zenoh/cube_poses         │           │        ▼                         │
  └───────────────────────────────────┘           │  print_frame() ─▶ stdout         │
                                                  └──────────────────────────────────┘
```

The server side is all ws-ips: it runs the cameras, the tracker and the Zenoh
router, and publishes the sb topic. This repo is only the subscriber and is meant
to run on the vehicle's companion computer, a Jetson or a Raspberry Pi, next to the
PX4 flight controller. It opens a Zenoh session, joins the router's network, and
decodes what arrives; it publishes nothing.

### Build: where the code comes from

```mermaid
flowchart LR
    proto["messages/custom/*.proto<br/>(copied from the ros2 branch)"] --> br["build.rs<br/>prost-build + vendored protoc"]
    br --> types["OUT_DIR/swarmbotix.custom.rs<br/>CubePoses, Vec3, Quat, ..."]
    proto --> sb["sb install ."]
    yaml["sb.module.yaml<br/>sb.workspace.yaml<br/>sb.flow.yaml"] --> sb
    sb --> gen["swarmbotix_io/subscribers/cube_poses.rs"]
    sb --> vault["sb vault<br/>(lets sb topic listen decode)"]
    types --> main["src/main.rs"]
    gen --> main
    main --> bin["target/release/cube_poses_printer"]
```


| Piece | File | Comes from |
|---|---|---|
| Message definitions (`CubePoses.proto`, `MarkerDetections.proto`) | [`messages/custom/`](messages/custom/) | byte-for-byte copies of the `ros2` branch's `messages/custom/`, which tracks ws-ips |
| Protobuf decode structs (`CubePoses`, `Vec3`, `Quat`, …) | generated into `OUT_DIR` | [`build.rs`](modules/cube_poses_printer/build.rs) via `prost-build` + vendored `protoc` |
| Zenoh subscriber (session + key → bytes / decoded message) | [`swarmbotix_io/subscribers/cube_poses.rs`](modules/cube_poses_printer/swarmbotix_io/subscribers/cube_poses.rs) | `sb install .` |
| Entry point: subscribe → decode → print | [`src/main.rs`](modules/cube_poses_printer/src/main.rs) | hand-written |
| Module manifest, workspace, flow | [`sb.module.yaml`](modules/cube_poses_printer/sb.module.yaml), [`sb.workspace.yaml`](sb.workspace.yaml), [`sb.flow.yaml`](sb.flow.yaml) | hand-written (sb 0.8 format) |

The `.proto` files in `messages/` are the single source on this branch: `build.rs`
compiles them directly, so the crate builds from a bare clone with only `cargo`.
`sb install .` additionally imports them into the local sb vault so
`sb topic listen` can decode the frames. The `ros2` branch holds the reference copy
of `messages/`. When ws-ips changes a message, update `ros2` first, copy its
`messages/` here unchanged, rebuild, and re-run `sb install . --force` so the vault
matches.

`CubePoses` carries the publisher timestamp (`stamp_sec`, `stamp_nanosec`),
`frame_seq`, the roster `cubes` (one `CubePose` per cube) and `frame`, a string
that names the axis convention of every pose in the message (see
[Reading the output](#reading-the-output)). An older `.proto` without `frame` still
decodes, but prost drops the field, so the label would be lost.

### The topic key

ws-ips publishes on `<device>/ws_ips/ips_track/zenoh/cube_poses`, where `<device>`
is the `device:` of the publishing host's `sb.config.yml`. This module's generated
subscriber defaults to its *own* key, so `main()` builds the ws-ips key and opens it
with `TopicOverrides.full`. The device comes from `--device <name>` or the
`IPS_DEVICE` environment variable; the default `*` is a Zenoh wildcard that matches
any device.

---

## How to run

### 0. What must already be running

This app only listens. The ws-ips pipeline has to be up on the camera host
(`sb up` in a [ws-ips](https://github.com/ubicoders/ws-ips) checkout), so that
`ips_track` is publishing `cube_poses` over Zenoh. Both machines must be able to
discover each other over Zenoh: the same LAN with multicast scouting (the default),
or a Zenoh router that both connect to.

### 1. One-time setup on this host

```bash
# Rust toolchain: https://rustup.rs (cargo must be on PATH)
# sb 0.8+:        https://github.com/swarmbotix/sbcli  (release zip -> ./install.sh)

git clone -b main <this repo> ips_onboard_px4
cd ips_onboard_px4

sb doctor                 # toolchain + transports present on this host
sb install . --force      # register workspace ips_onboard, import messages/custom
                          # into the vault, regenerate swarmbotix_io/
```

`sb install . --force` is the step that writes `modules/cube_poses_printer/swarmbotix_io/subscribers/cube_poses.rs`.
Re-run it after editing `sb.module.yaml`, `sb.workspace.yaml`, `sb.flow.yaml` or a
`.proto`. `--force` lets it overwrite a vault copy of the messages that differs
from the one in `messages/custom/`.

No system `protoc` is needed: `build.rs` uses `protoc-bin-vendored`.

`sb install .` registers `ips_onboard` at the folder it runs in, and `sb run` /
`sb up` build and start the module from there. Only one folder holds that name at
a time; `sb ws list` shows which. If it points at another checkout (for example one
on the `ros2` branch, which has no `sb.workspace.yaml`), re-run
`sb install . --force` from this clone. Two ways to run need no registration:
option A below, and the release binary after a build,
`modules/cube_poses_printer/target/release/cube_poses_printer --device elcom`.

### 2. Start it

Pick one. All three run the same binary and stop with **Ctrl+C**.

**A. Plain cargo, in this terminal** (quickest while developing)

```bash
cargo run --release --manifest-path modules/cube_poses_printer/Cargo.toml
```

**B. Through sb, in the current terminal** (same as A but sb builds it and sets
`SB_WORKSPACE` / `SB_MODULE` like a real deployment)

```bash
sb run --fg cube_poses_printer
```

**C. Through sb, detached in tmux** (how it runs on a robot)

```bash
sb up                     # cargo build --release, then start in tmux session sb-ips_onboard
sb attach                 # attach to the session to watch the output (Ctrl+B D to detach)
sb stop cube_poses_printer   # stop just this module
sb down                   # kill the whole session
```

`sb up` refuses to start when the session already exists; `sb down` first.

### 3. Choose the publisher's device (optional)

ws-ips publishes on `<device>/ws_ips/ips_track/zenoh/cube_poses`, where `<device>`
is the `device:` in the camera host's `~/.swarmbotix/sb.config.yml`. By default
this app subscribes with the wildcard `*`, which matches any device, so normally
nothing needs to be set.

To pin one device (for example when two IPS rigs share the network):

```bash
cargo run --release --manifest-path modules/cube_poses_printer/Cargo.toml -- --device elcom   # flag
IPS_DEVICE=elcom cargo run --release --manifest-path modules/cube_poses_printer/Cargo.toml   # environment variable
IPS_DEVICE=elcom sb run --fg cube_poses_printer  # works through sb too
```

The flag wins over the variable. The first line printed shows the key in use:

```
listening on */ws_ips/ips_track/zenoh/cube_poses …  (Ctrl+C to stop)
```

### 4. Check that frames are arriving

If nothing prints after the `listening on` line:

```bash
sb topic list                                                   # keys visible on the wire
sb topic listen '*/ws_ips/ips_track/zenoh/cube_poses' -t zenoh  # decode frames without this app
```

If `sb topic list` shows no `ws_ips/ips_track` key, the tracker is not running or
the two hosts cannot see each other over Zenoh. If it does but this app prints
nothing, the device filter is wrong: run without `--device` / `IPS_DEVICE`.

---

## Reading the output

Each frame prints a header line, then one line per cube in the roster (see the
example at the top).

The header holds `frame_seq`, the publisher timestamp (capture time of the camera
frame), the frame label in brackets, the roster size and how many cubes in it are
alive.

The frame label is `CubePoses.frame`, the axis convention of every pose in that
frame. ips_track picks it in its `output_frame.yaml` and relabels world and cube
body with the same axis swap, so all three labels describe the same geometry under
different axis names. The live server publishes `FRU` today.

| Label | x, y, z | Notes |
|---|---|---|
| `RDF` | right, down, forward | The board frame, the frame of the camera extrinsics. An empty field, from a publisher that predates it, prints as `RDF`. |
| `FRD` | forward, right, down | forward = board -y, right = board +x, down = board +z. PX4's convention. |
| `FRU` | forward, right, up | FRD with z flipped (up = board -z). Left-handed. |

Per alive cube:

- `cube_id`: 0-based, cube k owns marker ids `[5k .. 5k+4]`.
- `pos`: cube centre, **metres**, in the convention the frame label names.
- `euler`: XYZ Euler angles, **degrees**.
- `quat`: orientation as a unit quaternion `[x y z w]`.
- `cams`: distinct cameras that contributed to the fit.
- `rms`: RMS of per-vote centre disagreement, metres.
- `vel`: linear velocity, m/s, in the same convention. It appears only when the
  tracker runs its `kf` filter; the other filters set no velocity, so the line
  ends at `rms`.

Cubes not fused within the liveness window (the tracker's alive window, default
2 s) print as `stale` with the time they were last fused. Their pose fields are
cleared and only `cube_id` and `last_seen_*` are meaningful.

---

## Inspect / change the wiring

```bash
sb io list                                   # this module's entries
sb ws check                                  # manifests, types, generated files, flow
sb topic list                                # what's live on the wire right now
sb topic listen '*/ws_ips/ips_track/zenoh/cube_poses' -t zenoh   # decode live frames
```

`swarmbotix_io/` is regenerated by `sb install .` and `sb io update`; keep decoding
logic in `src/`, not in the generated file.

---

## Troubleshooting

- **No frames print**: confirm the tracker is up and reachable: `sb topic list`.
  Across machines both hosts need Zenoh peer discovery or a Zenoh router.
- **Decode errors**: `messages/custom/*.proto` must match the publisher's schema.
  Re-copy them from the `ros2` branch and rebuild.
- **`sb install .` reports a message conflict**: the vault already holds a different
  copy; pass `--force`.
