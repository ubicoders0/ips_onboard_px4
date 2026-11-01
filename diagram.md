# IPS cube pose into PX4: the current design

**Goal.** Fly the drone indoors on the position the room's camera system
measures. The drone's flight controller receives the indoor position and
orientation of the drone, fuses them into its own flight state, can optionally
add a downward optical-flow sensor, and reports back what it received and what
it fuses, both to its own console and to the companion computer.

**One sentence.** The indoor positioning system tracks a marker cube on the
drone, the onboard Jetson computer turns that pose into a flight-controller
message and sends it over the USB cable, PX4's state estimator fuses it, and a
small flight-controller module answers with a message called `ubicoders_ips_debug` that
shows the pose it received, the optical-flow sensor's raw values, which
sources the estimator fuses, and the estimator's result.

**Status.** Everything below is implemented: the firmware image compiles, and
the Jetson packages have unit tests for the frame relabelling and the
`VehicleOdometry` fields. The FMU on the drone still runs an **older
firmware**: it has not been flashed with the build described here. Until
`./flash.sh` has been run once (section 8), what the board does is not what
this document describes. Nothing has flown yet; section 11 lists what is still
open.

This document explains every term the first time it appears. The two repos
are expected side by side in one folder (here `/home/el/Github`):
`ips_onboard_px4` (this repo, the Jetson software) and `PX4-Autopilot` (the
flight-controller firmware). Relative links from here into the firmware repo
start with `../PX4-Autopilot/`.

---

## 1. The hardware and the links

The **IPS** (Indoor Positioning System) is a set of cameras on the room's
ceiling plus a PC, the **IPS server**, running the `ws-ips` software. It looks
for **markers**, printed black-and-white squares like QR codes, and computes
where they are. The drone carries a **cube** with a marker on each face, so the
IPS can compute the **pose** of the cube centre, meaning its position and
orientation. Every cube has a numeric **cube id**; this drone's cube is id 1
(`IPS_CUBE_ID=1` in [`.env`](.env)), and this document always talks about that
one cube.

The IPS server publishes each cube pose over the room's network using
**Zenoh**, a publish/subscribe network protocol, with the data encoded as
**protobuf**, a compact binary format defined in the file `CubePoses.proto`.

On the drone there are two computers:

- The **Jetson** is the **companion computer**, a small Linux computer that
  runs **Docker** containers (isolated, pre-built software environments) and
  **ROS 2**, the robotics middleware used in this repo (version **Jazzy**). In
  ROS 2, programs are called **nodes**, and nodes exchange **messages** on
  named **topics**, for example a topic called `/ips/cube_1/pose`.
- The **FMU** (Flight Management Unit) is the flight controller board, a
  Pixhawk-class board of the **v5** generation. It runs **PX4**, the
  open-source autopilot firmware. This project uses the `ubicoders_v1.17.0`
  fork of PX4 version 1.17, and the build target for this board is named
  `px4_fmu-v5_default`.

The Jetson and the FMU are joined by a USB cable, which Linux shows as the
serial device `/dev/ttyACM0`.

The drone can also carry an **H-Flow**, a Holybro sensor module that combines
**optical flow** (a downward camera that measures how fast the ground slides
past) with a **rangefinder** (a laser that measures height above the ground).
It talks to the FMU over **CAN**, a two-wire bus common in vehicles, using the
**DroneCAN** protocol, and plugs into the FMU's **CAN1** port.

```mermaid
flowchart LR
    subgraph ceiling["Room"]
        cams["Cameras"] --> server["IPS server PC<br/>ws-ips, Zenoh"]
    end
    server == "LAN / WiFi<br/>Zenoh, protobuf" ==> jetson

    subgraph drone["Drone"]
        jetson["Jetson<br/>(Docker, ROS 2 Jazzy)"]
        fmu["FMU v5<br/>(PX4 firmware)"]
        cube["Cube with markers<br/>(seen by the cameras)"]
        hflow["H-Flow<br/>(optical flow + rangefinder)"]
        jetson == "USB cable<br/>/dev/ttyACM0, uXRCE-DDS" ==> fmu
        hflow -- "CAN1, DroneCAN" --> fmu
        fmu -. "TELEM1 port" .-> radio1["Telemetry radio (air)"]
    end

    radio1 -. "radio link, MAVLink" .-> radio2["Telemetry radio (ground)"]
    radio2 --> qgc["Laptop: QGC"]
```

There is a second, slower link to the FMU on the right of the diagram. **QGC**
(QGroundControl) is the ground-station program on a laptop. It talks to PX4
with **MAVLink**, the long-standing drone telemetry protocol. Normally QGC uses
the USB cable for that. In this design the USB cable is taken over for ROS 2
traffic, so QGC moves to a **telemetry radio**: a pair of small serial radios,
one plugged into the FMU's **TELEM1** port and one into the laptop's USB. The
radio runs at 57600 **baud** (bits per second), slow but enough for what we
need it for: the **MAVLink Console**, a QGC window that gives a command line on
the FMU. That command line is PX4's shell, called **nsh**, and one of its
commands, `listener`, prints the latest value of any internal PX4 topic.

---

## 2. The data path, hop by hop

Inside PX4, programs are called **modules** and they exchange data on internal
topics, just like ROS 2 nodes, through a bus called **uORB**. A PX4 topic that
matters here is `vehicle_visual_odometry`. PX4 calls any non-GPS position
source, such as a camera system, **external vision** (EV), and this topic is
where an external vision pose is expected to arrive.

To get a ROS 2 message into a uORB topic, PX4 uses **uXRCE-DDS**. ROS 2 nodes
talk to each other over **DDS** (Data Distribution Service), a network protocol
too heavy for a flight controller, so uXRCE-DDS splits the job in two. The
**client** is a stock PX4 module, `uxrce_dds_client`, that speaks a compact
protocol over the USB serial link. The **agent** is a Linux program on the
Jetson, `MicroXRCEAgent`, that sits on the other end of the cable and joins the
ROS 2 network. Topics that the agent carries from ROS 2 into PX4 are named
`/fmu/in/...`, and topics PX4 streams out are named `/fmu/out/...`. The list
of which uORB topics cross the link is a firmware file, `dds_topics.yaml`.
The client also synchronises the two clocks, so a time stamp written on the
Jetson arrives in PX4 converted to PX4's own clock.

The first ROS 2 node in this repo is the **bridge**, package
`ips_ros2_bridge`. It subscribes to Zenoh and republishes the cube poses as ROS
2 topics under `/ips`. For each cube it also publishes a pose in PX4's axis
convention, frame `ips_frd` (section 3), on `/ips/cube_<id>/pose`, and, when
the IPS tracker estimates one, a velocity on `/ips/cube_<id>/velocity`.

The second node is **`ips_to_px4`**, package `ips_px4_link`. It turns each
pose into the PX4 message `VehicleOdometry` and publishes it on
`/fmu/in/vehicle_visual_odometry`. It forwards the **position**, the
**orientation** (on by default, parameter `send_orientation`) and, only if
enabled, the **velocity** (off by default, parameter `send_velocity`).

The third node, **`px4_to_ips`** (same package), goes the other way and is
the one thing this repo sends back to the IPS server. It reads PX4's fused
state, `/fmu/out/vehicle_local_position_v1` (the FMU's position and velocity,
NED; the `_v1` because that message has version 1) and
`/fmu/out/vehicle_attitude`, adds the lever arm back so the point is the cube
centre again, relabels it into the server's axis convention (`FRU`), and
publishes it over Zenoh as a `CubePoses` protobuf with one cube, the tracked
cube's id (or -1 with `alive` false while the IPS does not detect it), on
`jon/fmc/ros2/zenoh/px4_cube_poses` (section 3, "The way back"). Rerun on the
server can then draw PX4's estimate next to the cube the cameras see, once
the server's `ips_viz` subscribes to that key (README, "PX4's estimate back to
the IPS server").

On the FMU, **EKF2**, PX4's state estimator, is the module that combines
sensors into the position the drone actually flies on. It reads
`vehicle_visual_odometry` and, depending on the boot switches (section 4),
fuses it. Its result is the uORB topic **`vehicle_local_position`**, the
position, velocity and height that the position controller (`mc_pos_control`)
flies on. The H-Flow's raw values arrive on two more uORB topics,
`vehicle_optical_flow` and `distance_sensor`, through PX4's DroneCAN driver.

The new PX4 module **`ubicoders_ips_debug`** reads all of these and publishes one
summary message, `ubicoders_ips_debug` (section 6), which the client streams back out as
`/fmu/out/ubicoders_ips_debug`.

```mermaid
flowchart TB
    A["IPS server<br/>Zenoh topic .../ips_track/zenoh/cube_poses<br/>protobuf CubePoses"]
    A --> B["bridge (ROS 2 node)<br/>relabels to FRD, frame ips_frd<br/>/ips/cube_1/pose, /ips/cube_1/velocity"]
    B --> C["ips_to_px4 (ROS 2 node)<br/>VehicleOdometry: position, q (w,x,y,z),<br/>velocity only if send_velocity<br/>/fmu/in/vehicle_visual_odometry"]
    C --> D["MicroXRCEAgent (agent)<br/>serial --dev /dev/ttyACM0"]
    D == "USB" ==> E["uxrce_dds_client (PX4 module, stock)<br/>uORB vehicle_visual_odometry"]
    E --> K["ekf2 (stock)<br/>fuses EV per the FUSE_IPS switch<br/>uORB vehicle_local_position"]
    HF["H-Flow on CAN1<br/>uavcan driver (stock)"] --> HFT["uORB vehicle_optical_flow,<br/>distance_sensor"]
    HFT --> K
    E --> F["ubicoders_ips_debug (PX4 module, new)<br/>uORB ubicoders_ips_debug"]
    HFT --> F
    K -- "vehicle_local_position,<br/>estimator_status_flags" --> F
    F --> G["uxrce_dds_client (same module)<br/>streams ubicoders_ips_debug out"]
    G == "USB" ==> H["MicroXRCEAgent<br/>/fmu/out/ubicoders_ips_debug"]
    H --> I["You, on the Jetson:<br/>ros2 topic echo /fmu/out/ubicoders_ips_debug"]
    F -.-> J["You, in the MAVLink Console:<br/>listener ubicoders_ips_debug"]
    K --> P["mc_pos_control<br/>(flies on vehicle_local_position)"]
```

`estimator_status_flags` is a uORB topic in which EKF2 reports, flag by flag,
what it is fusing right now; `ubicoders_ips_debug` copies five of those flags (section 6).

The same path as a table:

| # | Where | Piece | Input | Output |
|---|---|---|---|---|
| 1 | IPS server | `ws-ips` tracker | camera images | Zenoh `CubePoses` |
| 2 | Jetson | bridge (`ips_ros2_bridge`) | Zenoh | `/ips/cube_1/pose` (`PoseStamped`, frame `ips_frd`), `/ips/cube_1/velocity` (`TwistStamped`, only with the tracker's `kf` filter) |
| 3 | Jetson | `ips_to_px4` (`ips_px4_link`) | `/ips/cube_1/pose`, `/ips/cube_1/velocity` | `/fmu/in/vehicle_visual_odometry` (`px4_msgs/VehicleOdometry`) |
| 4 | Jetson | `MicroXRCEAgent` | ROS 2 `/fmu/in/*` | bytes on the USB cable |
| 5 | FMU | `uxrce_dds_client` (stock, started on USB by the boot profile) | bytes on the USB cable | uORB `vehicle_visual_odometry` |
| 6 | FMU | `ekf2` (stock, no source change) | `vehicle_visual_odometry`, `vehicle_optical_flow`, `distance_sensor`, IMU | uORB `vehicle_local_position`, `estimator_status_flags` |
| 7 | FMU | `ubicoders_ips_debug` (new) | the topics of rows 5 and 6, and the two H-Flow topics | uORB `ubicoders_ips_debug` |
| 8 | FMU to Jetson | `uxrce_dds_client` + agent | uORB `ubicoders_ips_debug` | ROS 2 `/fmu/out/ubicoders_ips_debug` |
| 9 | Jetson to IPS server | `px4_to_ips` (`ips_px4_link`) | `/fmu/out/vehicle_local_position_v1`, `/fmu/out/vehicle_attitude` | Zenoh `jon/fmc/ros2/zenoh/px4_cube_poses` (`CubePoses`, same cube id or -1, FRU, cube centre) |

What `ips_to_px4` puts in each `VehicleOdometry`, one per incoming pose:

| Field | Value |
|---|---|
| `timestamp`, `timestamp_sample` | the Jetson's ROS time when the pose arrived, in microseconds (converted to PX4 time by the client) |
| `pose_frame` | 1, NED (section 3) |
| `position` | the `ips_frd` position, unchanged |
| `q` | the cube orientation, reordered from the bridge's (x, y, z, w) to PX4's (w, x, y, z) and normalised; `[NaN, 0, 0, 0]` when `send_orientation` is off or the quaternion is unusable |
| `orientation_variance` | 0.01 rad² per axis when `q` is sent, else NaN |
| `velocity_frame`, `velocity` | 1 (NED) and the `ips_frd` velocity unchanged, when `send_velocity` is on and the last velocity sample is less than 0.2 s old; else NaN |
| `velocity_variance` | 0.01 (m/s)² per axis when a velocity is sent, else NaN |
| `angular_velocity`, `position_variance` | NaN |
| `reset_counter`, `quality` | 0 |

**NaN** ("Not a Number") is the float value PX4 reads as "unknown or not
provided". A **quaternion** is the four-number form of a 3-D rotation that
PX4 uses for attitude; **attitude** is the drone's orientation (roll, pitch
and **yaw**, the heading).

---

## 3. The frames along the way

A **frame** is the convention for which way x, y and z point. The pose is
relabelled once on its way, by the bridge; after that, nothing rotates it.

- **RDF** is the IPS board frame: the calibration board that defined the IPS
  world lay on the floor; x right (along its rows), y down (along its columns,
  toward the bottom row), z forward, which for a board on the floor means into
  the floor. The IPS server publishes in it, or in one of two relabellings of
  it that it names in the message: **FRD** (x forward = board −y, y right =
  board +x, z down = board +z) or **FRU** (the same with z up).
- **FRD** (forward, right, down) is also PX4's convention for the drone body:
  x out of the nose, y out of the right side, z out of the bottom.
- **NED** (north, east, down) is PX4's convention for the world: the same
  axes as a world FRD, with x called north.

```mermaid
flowchart LR
    rdf["RDF (board)<br/>x right, y down, z forward"]
    fru["FRU<br/>x forward, y right, z up"]
    frd["FRD (bridge, ips_frd)<br/>x forward, y right, z down"]
    ned["NED (PX4)<br/>same axes, x = north"]
    rdf -- "bridge<br/>(x,y,z) → (−y, x, z)" --> frd
    fru -- "bridge<br/>(x,y,z) → (x, y, −z)" --> frd
    frd -- "ips_to_px4<br/>unchanged, pose_frame NED" --> ned
```

**The convention.** The bridge's world `ips_frd` *is* PX4's NED by
definition: x is the IPS board's forward direction (board −y, toward the
board's top row) and PX4 calls it north; y is board right, called east; z is
down. North here is not magnetic north. EKF2 takes its heading from the IPS
(section 5), so "north" is simply the IPS forward axis, and no rotation is
needed anywhere. On the drone, `ubicoders_ips_debug` and `vehicle_local_position` x
therefore grow when the drone moves toward the IPS forward side of the room,
y grows toward the IPS right side, and z grows downward (z = 0 at the board's
plane, so a drone above the floor has a negative z).

**The cube.** The bridge relabels the cube body with the same axis swap, so
the cube's own axes are FRD too: x out of its front face, y out of its right
face, z out of its bottom face. That is PX4's body frame, and the bridge's
quaternion is already exactly PX4's `q` (the rotation from body FRD to world
NED), stored in a different order. `ips_to_px4` only reorders it. This holds
**only if the cube is mounted front face to the drone's nose and bottom face
down**. Any other mounting would need a fixed rotation that is not
implemented; PX4 would then fly on a heading off by the mounting angle (see
[`PX4_FRAMES.md`](ros2_ws/src/ips_ros2_bridge/PX4_FRAMES.md), last section).

Two quick values: a cube level on the floor with its front face toward the IPS
forward side gives `q = [1, 0, 0, 0]`; turned 90° to the right (clockwise seen
from above), `q ≈ [0.7071, 0, 0, 0.7071]`, a yaw of +90°.

**The lever arm.** The IPS measures the cube centre, not the FMU. The cube sits
about 20 cm above the FMU. Nothing on the Jetson corrects for that. The PX4
parameters `EKF2_EV_POS_X`, `_Y`, `_Z` hold the cube centre's position relative
to the FMU in body FRD, in metres (z down, so "above" is negative): the boot
profile sets `0.0, 0.0, -0.20`, a placeholder until it is measured
(section 11). EKF2 rotates this offset by its own attitude on every sample, so
the correction stays right when the drone tilts, which a constant offset on
the Jetson could not do. Strictly, the offset is relative to EKF2's body
origin, which is the FMU's IMU while the `EKF2_IMU_POS_*` parameters keep their
stock value 0.

**The way back.** `px4_to_ips` undoes these steps for PX4's estimate. It adds
the lever arm rotated by PX4's attitude, `p_cube = p_fmu + R(q) * (0, 0, -0.20)`
(`IPS_PX4_LEVER_ARM`, kept equal to `EKF2_EV_POS_*`), takes NED as `ips_frd`,
reorders `q` from (w, x, y, z) to (x, y, z, w), and applies the exact inverse
of the bridge's relabelling for the server's convention (`IPS_PX4_FRAME`,
default `FRU`, what the server's `output_frame.yaml` says now):

| From FRD | to `FRU` | to `RDF` (board) | to `FRD` |
|---|---|---|---|
| position, velocity (x, y, z) | (x, y, −z) | (y, −x, z) | unchanged |
| quaternion (x, y, z, w) | (−x, −y, z, w) | (y, −x, z, w) | unchanged |

The result is the cube centre in the same convention as the server's own
cubes, so PX4's cube and the tracked cube can be compared one to one. This only
holds while PX4 fuses the IPS (cases 1 and 3, section 5); in case 2 PX4's
origin and north are its own.

---

## 4. The four switches and the fallback

A PX4 **parameter** is a named setting stored on the FMU, such as
`SYS_USB_AUTO`. Normally it is changed from QGC or a console. Here every
parameter this project needs is set by a **boot profile**, a script inside the
firmware image,
[`rc.ubicoders_ips`](../PX4-Autopilot/ROMFS/px4fmu_common/init.d/rc.ubicoders_ips),
that PX4's main boot script `rcS` runs early on every boot, before the
sensors, EKF2 and the CAN driver start. It forces each value with
`param set`, so the firmware image defines the vehicle: there is no parameter
file, no SD card file and no console step. Four **switches** at the top of the
script choose what it does: two say which sensor links exist on the vehicle
(`IPS`, `HFLOW`), two say what EKF2 may **fuse**, that is, combine into its
flight state (`FUSE_IPS`, `FUSE_HFLOW`). To change one: edit it, rebuild,
flash (section 8).

| Switch | Value | Meaning |
|---|---|---|
| `IPS` | `0` | No companion link. `SYS_USB_AUTO` forced back to 2 (the stock value: MAVLink on USB, QGC works over USB). `uxrce_dds_client` and `ubicoders_ips_debug` do not start. |
| | `1` | `uxrce_dds_client` starts on USB (`/dev/ttyACM0`) and `ubicoders_ips_debug` starts. `SYS_USB_AUTO` forced to 0, so MAVLink leaves the USB port. |
| `HFLOW` | `0` | No H-Flow: CAN driver off (`UAVCAN_ENABLE 0`). |
| | `1` | H-Flow on CAN1: driver on, raw flow and range published. Whether EKF2 fuses them is decided by `FUSE_HFLOW`. |
| `FUSE_IPS` | `0` | EKF2 ignores the IPS pose; `ubicoders_ips_debug` still echoes it. |
| | `1` | EKF2 fuses the IPS pose as external vision: position, height and yaw. The IPS becomes the **height reference**, the height source EKF2 follows (section 5). |
| `FUSE_HFLOW` | `0` | EKF2 ignores the optical flow and the range. |
| | `1` | EKF2 fuses the optical flow and the rangefinder. The range is the height reference unless the IPS is fused too. |

The image as built has all four at `1`.

**The fallback.** A sensor that is off cannot be fused; the script zeroes the
matching FUSE switch:

- `FUSE_IPS` is forced to 0 when `IPS = 0`;
- `FUSE_HFLOW` is forced to 0 when `HFLOW = 0`.

So `FUSE_HFLOW 1` with `HFLOW 0` quietly becomes "H-Flow not fused". The
script prints the switches and the effective FUSE values on the boot console:

```
ubicoders_ips: IPS=1 HFLOW=1 -> fuse ips=1 hflow=1
```

```mermaid
flowchart LR
    ips{"IPS = 1?"}
    fis{"FUSE_IPS = 1?"}
    zi["script sets FUSE_IPS = 0"]
    fi["IPS fused<br/>fuse ips = 1"]
    ni["IPS not fused<br/>fuse ips = 0"]
    ips -- yes --> fis
    ips -- no --> zi
    zi --> ni
    fis -- yes --> fi
    fis -- no --> ni
    hf{"HFLOW = 1?"}
    fhs{"FUSE_HFLOW = 1?"}
    zh["script sets FUSE_HFLOW = 0"]
    fh["H-Flow fused<br/>fuse hflow = 1"]
    nh["H-Flow not fused<br/>fuse hflow = 0"]
    hf -- yes --> fhs
    hf -- no --> zh
    zh --> nh
    fhs -- yes --> fh
    fhs -- no --> nh
    fi --> res["case = fuse ips + 2 × fuse hflow<br/>0 none, 1 IPS, 2 H-Flow, 3 both"]
    ni --> res
    fh --> res
    nh --> res
```

One consequence of `IPS 0`: no DDS client runs, so nothing reaches the Jetson
and `ubicoders_ips_debug` is not started. To watch an H-Flow-only case from ROS 2, use
`IPS 1`, `HFLOW 1`, `FUSE_IPS 0`, `FUSE_HFLOW 1`: the link is up, the IPS pose
still arrives and is echoed, but EKF2 does not fuse it.

The full truth table, the parameter list per case and the persistence rules
are in
[`PX4-Autopilot/notes/ubicoders_ips/README.md`](../PX4-Autopilot/notes/ubicoders_ips/README.md).

---

## 5. The four fusion cases

The case number is the same everywhere: bit 0 = IPS fused, bit 1 = H-Flow
fused, so it is `fuse ips` + 2 × `fuse hflow` from the boot echo, and the
`ekf2_case` field of `ubicoders_ips_debug` uses the same numbering.

**What the profile sets when the IPS is fused.** `EKF2_EV_CTRL 11`: fuse the
EV horizontal position (bit 0), vertical position (bit 1) and yaw (bit 3); the
velocity bit (bit 2) is deliberately off for now. `EKF2_HGT_REF 3`: vision is
the **height reference**, the source EKF2's height converges to when several
height sources are active. `EKF2_MAG_TYPE 5`: the magnetometer is not used at
all; indoors its field is distorted by motors and steel, and two yaw sources
would fight. The noise comes from parameters (`EKF2_EV_NOISE_MD 1`,
`EKF2_EVP_NOISE 0.05` m, `EKF2_EVA_NOISE 0.05` rad), the delay is
`EKF2_EV_DELAY 5` ms (a placeholder, section 11), GNSS is off
(`EKF2_GPS_CTRL 0`), the lever arm is as in section 3, and the RC flight-mode
switch is set up for Offboard (channel 7: low = Stabilized, high = Offboard).
**Stabilized** is the mode in which the pilot's sticks set the attitude and
throttle directly; **Offboard** is the mode in which the companion computer
sends the setpoints. **Position** mode, in which the sticks command velocity
and the drone holds its position when they are centred, is not on that switch
(section 11).

**What the profile sets when the H-Flow is fused.** `EKF2_OF_CTRL 1` (fuse
optical flow), `EKF2_RNG_CTRL 1` (fuse the range in conditional mode: only low
and slow, below `EKF2_RNG_A_HMAX 10` m), GNSS off, and `EKF2_HGT_REF 2` (range
as height reference) **only when the IPS is not fused**: with both, the IPS
stays the height reference.

EKF2 itself is stock: no source file of the estimator is changed.

What `vehicle_local_position` (and so `mc_pos_control`) means in each case:

| Case (`ekf2_case`) | Switches, for example | `vehicle_local_position` |
|---|---|---|
| 0 none | `FUSE_IPS 0`, `FUSE_HFLOW 0` | No horizontal aiding: `xy_valid` and `v_xy_valid` false. Height from the barometer in practice (the saved `EKF2_HGT_REF` source is not fused, and EKF2 falls back to the barometer). Only Stabilized or Altitude mode can fly. |
| 1 IPS only | `IPS 1`, `HFLOW 0`, `FUSE_IPS 1`, `FUSE_HFLOW 0` (or `HFLOW 1` with `FUSE_HFLOW 0`) | Position, height and yaw in the IPS frame: x toward IPS forward, y toward IPS right, z down from the board's plane; the position is the FMU's, the cube position moved by the lever arm. Yaw from the IPS attitude, no magnetometer. Velocity is EKF2's estimate from the IMU and the IPS position (EV velocity is not fused). Position and Offboard modes can fly. |
| 2 H-Flow only | `IPS 1`, `HFLOW 1`, `FUSE_IPS 0`, `FUSE_HFLOW 1` | Horizontal velocity from optical flow; horizontal position is integrated from it (it drifts, and its origin is where EKF2 started). Height from the range to the floor (range height reference). Yaw from the magnetometer (stock automatic mode), so x is magnetic north, not IPS forward. |
| 3 IPS + H-Flow | all four `1` | As case 1, in the IPS frame, with optical flow as an additional velocity aid and the range as a secondary height source; the IPS stays the height reference. |

---

## 6. The `ubicoders_ips_debug` message

PX4 messages are defined in small text files in the firmware's `msg/` folder.
One such file generates two things: the uORB topic on the FMU and the matching
ROS 2 message type in **`px4_msgs`**, the ROS 2 package that holds ROS 2 copies
of all PX4 message definitions (this repo's copy is
[`ros2_ws/src/px4_msgs`](ros2_ws/src/px4_msgs)). Both ends serialise by these
definitions, so the two copies must match byte for byte. The file is
[`msg/UbicodersIpsDebug.msg`](../PX4-Autopilot/msg/UbicodersIpsDebug.msg), and it shows every
fusion case side by side in five blocks plus the case:

| Block | Fields | Source (uORB) |
|---|---|---|
| 1. IPS as received | `ips_timestamp`, `ips_timestamp_sample`, `ips_seq` (samples counted since `ubicoders_ips_debug` started), `ips_age_us` (how old the last sample is when this message is published), `ips_pose_frame` (1 = NED), `ips_position` [m], `ips_q` (w, x, y, z), `ips_velocity` [m/s] | `vehicle_visual_odometry` |
| 2. H-Flow raw | `flow_rate` [rad/s, about body x and y], `flow_quality` [0..255], `range_m` [m], `range_signal_quality` [%] | `vehicle_optical_flow`, `distance_sensor` |
| case | `ekf2_case`, and the flags `cs_ev_pos` (EV position fused), `cs_ev_hgt` (EV height fused), `cs_ev_yaw` (EV yaw fused), `cs_opt_flow` (optical flow fused), `cs_rng_hgt` (range fused for height) | `estimator_status_flags` |
| 3. EKF2, H-Flow only | `ekf2_hflow_position`, `ekf2_hflow_velocity` (NED), `ekf2_hflow_xy_valid`, `ekf2_hflow_v_xy_valid` | `vehicle_local_position` while `ekf2_case` is 2 |
| 4. EKF2, IPS only | `ekf2_ips_position`, `ekf2_ips_velocity`, `ekf2_ips_xy_valid`, `ekf2_ips_v_xy_valid` | `vehicle_local_position` while `ekf2_case` is 1 |
| 5. EKF2, IPS + H-Flow | `ekf2_ips_hflow_position`, `ekf2_ips_hflow_velocity`, `ekf2_ips_hflow_xy_valid`, `ekf2_ips_hflow_v_xy_valid` | `vehicle_local_position` while `ekf2_case` is 3 |

**`ekf2_case`** = (`cs_ev_pos` ? 1 : 0) + (`cs_opt_flow` ? 2 : 0): bit 0 = IPS
fused, bit 1 = H-Flow fused, so 0 nothing, 1 IPS only, 2 H-Flow only, 3 both,
the numbering of section 5 (constants `EKF2_CASE_NONE`, `EKF2_CASE_IPS`,
`EKF2_CASE_HFLOW`, `EKF2_CASE_IPS_HFLOW` = 0, 1, 2, 3). It is taken from what
EKF2 actually fuses (the live estimator flags), not from the switches, so a value lower than the boot echo
means EKF2 rejected, or has not yet started, a source.

PX4 runs one estimator, so only one of blocks 3 to 5 holds numbers at a time:
the block of the live case. The other two are NaN / false, and all three are
while `ekf2_case` is 0.

**When it is published.** On every `vehicle_visual_odometry` sample (so at
the IPS rate while poses arrive), and in addition every 100 ms when no
sample has arrived for 100 ms, a **10 Hz fallback**. With the IPS off or the
cube hidden, the message therefore keeps coming at 10 Hz and the H-Flow and
EKF2 blocks stay visible.

**The 1 s staleness rule.** An input older than 1 s counts as missing: block 2
reads NaN / 0, `ekf2_case` reads 0 with all flags false when
`estimator_status_flags` is stale, and blocks 3 to 5 are NaN / false when
`vehicle_local_position` is stale. Block 1 is the exception: it is NaN / 0 only
before the first sample; afterwards it keeps the last sample, and its
`ips_age_us` keeps growing, which is how you see that the IPS stopped.

On the FMU, `ubicoders_ips_debug status` prints the sample counter, the last position,
its age and the current `ekf2_case` with its name.

---

## 7. Work done

### 7a. PX4 firmware, repo `PX4-Autopilot`, target `px4_fmu-v5_default`

| File | What it is |
|---|---|
| [`msg/UbicodersIpsDebug.msg`](../PX4-Autopilot/msg/UbicodersIpsDebug.msg) | New message, section 6. |
| [`msg/CMakeLists.txt`](../PX4-Autopilot/msg/CMakeLists.txt) | `UbicodersIpsDebug.msg` added to the message list. |
| [`src/modules/ubicoders_ips_debug/`](../PX4-Autopilot/src/modules/ubicoders_ips_debug) | New module (`Kconfig`, `CMakeLists.txt`, `UbicodersIpsDebug.hpp`, `UbicodersIpsDebug.cpp`): wakes on each `vehicle_visual_odometry` sample and on a 10 Hz timer, fills the five blocks, publishes `ubicoders_ips_debug`. |
| [`boards/px4/fmu-v5/default.px4board`](../PX4-Autopilot/boards/px4/fmu-v5/default.px4board), [`boards/px4/fmu-v6x/default.px4board`](../PX4-Autopilot/boards/px4/fmu-v6x/default.px4board) | `CONFIG_MODULES_UBICODERS_IPS_DEBUG=y`, so the module is compiled into those boards' firmware. |
| [`src/modules/uxrce_dds_client/dds_topics.yaml`](../PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml) | `/fmu/out/ubicoders_ips_debug` (type `px4_msgs::msg::UbicodersIpsDebug`) under `publications:`. |
| [`ROMFS/px4fmu_common/init.d/rc.ubicoders_ips`](../PX4-Autopilot/ROMFS/px4fmu_common/init.d/rc.ubicoders_ips) | New boot profile: the four switches, the fallback, the parameters per case, and with `IPS 1` the start of `uxrce_dds_client start -t serial -d /dev/ttyACM0 -b 921600` and `ubicoders_ips_debug start`. The client retries every second until the USB port exists, so boot order does not matter. |
| [`ROMFS/px4fmu_common/init.d/rcS`](../PX4-Autopilot/ROMFS/px4fmu_common/init.d/rcS), [`ROMFS/px4fmu_common/init.d/CMakeLists.txt`](../PX4-Autopilot/ROMFS/px4fmu_common/init.d/CMakeLists.txt) | One sourcing line in `rcS` right after the board defaults block; the script listed in the ROMFS build. The board folders' boot scripts are untouched. |
| [`notes/ubicoders_ips/README.md`](../PX4-Autopilot/notes/ubicoders_ips/README.md), [`notes/ubicoders_ips/BENCH.md`](../PX4-Autopilot/notes/ubicoders_ips/BENCH.md) | The profile reference (truth table, parameters per case) and the step-by-step bench procedure. |

EKF2, the DDS client, the DroneCAN driver and the position controller are
stock.

### 7b. Jetson, repo `ips_onboard_px4`

The Jetson software is built into one Docker image by the file `Dockerfile`
and run by **docker compose**, which reads `compose.yaml` to start
**services**, each a container from that image. Inside the image the ROS 2
packages are compiled with **colcon**, the ROS 2 build tool, from the folder
`ros2_ws/src`.

| File | What it is |
|---|---|
| [`ros2_ws/src/ips_ros2_bridge/`](ros2_ws/src/ips_ros2_bridge) | The bridge: Zenoh to `/ips/*`, plus the derived `/ips/cube_<id>/pose`, `/velocity` and tf in frame `ips_frd` (`frames.py` does the relabelling, with tests). |
| [`ros2_ws/src/ips_ros2_bridge/PX4_FRAMES.md`](ros2_ws/src/ips_ros2_bridge/PX4_FRAMES.md) | The frame conversion step by step, and the PX4 side of it. |
| [`ros2_ws/src/ips_px4_link/`](ros2_ws/src/ips_px4_link) | New package. `convert.py`: the `VehicleOdometry` field values (pure Python). `node.py`: the node `ips_to_px4` with parameters `cube_id` (`IPS_CUBE_ID`), `send_orientation` (`IPS_SEND_ORIENTATION`, default on), `send_velocity` (`IPS_SEND_VELOCITY`, default off). `feedback.py`: PX4's state -> one `CubePose` in the server's convention, lever arm applied (pure Python). `feedback_node.py`: the node `px4_to_ips` with parameters `cube_id` (`IPS_CUBE_ID`, the tracked cube; sent as -1 while the IPS does not detect it), `frame` (`IPS_PX4_FRAME`, default `FRU`), `lever_arm` (`IPS_PX4_LEVER_ARM`, default `0,0,-0.20`), `zenoh_key` (`IPS_PX4_ZENOH_KEY`, default `jon/fmc/ros2/zenoh/px4_cube_poses`). `launch/onboard.launch.py`: starts the bridge, `ips_to_px4`, `px4_to_ips` and the agent together (the agent is restarted 2 s after it exits). `test/`: position, quaternion reorder and normalisation, velocity on / off / too old; the FRD -> server-frame inverse against the bridge's `frames.py`, the lever arm. |
| [`ros2_ws/src/px4_msgs/`](ros2_ws/src/px4_msgs) | The `px4_msgs` package with every `.msg` from the fork's `msg/`, including `UbicodersIpsDebug.msg`, byte for byte. |
| [`Dockerfile`](Dockerfile) | Builds `px4_msgs` in its own stage (10 to 30 minutes on the Jetson, rerun only when it changes), then the other packages. |
| [`compose.yaml`](compose.yaml), [`.env`](.env) | One service, `onboard`, running `ros2 launch ips_px4_link onboard.launch.py` (four processes), with `/dev` mounted, `privileged` and the `dialout` group for the USB port; `.env` sets `IPS_CUBE_ID=1`. |
| [`entrypoint.sh`](entrypoint.sh) | Sources ROS 2 and the workspace, then runs the bridge alone (no arguments, or flags) or the given command. |
| [`flash.sh`](flash.sh) | Flashes the firmware onto the FMU and restarts `onboard` (section 8). |

One ROS 2 detail that bites first-time users: every topic has a **QoS**
(quality of service) setting, and PX4's topics use **best effort** delivery.
A reader that asks for reliable delivery, the ROS 2 default, receives nothing.
Every `ros2 topic echo` in this document therefore carries
`--qos-reliability best_effort`, and the nodes use the same setting in code.

---

## 8. Start-up order

**Flashing.** On the Jetson, from this repo:

```bash
./flash.sh                # reboot the FMU into its bootloader over ROS 2, stop, flash, start
./flash.sh --no-reboot    # the same without the ROS 2 reboot (FMU without a uXRCE-DDS session)
```

It (1) sends PX4 the reboot-to-bootloader command (`VehicleCommand` 246 with
`param1` 3 on `/fmu/in/vehicle_command`) if a uXRCE-DDS session is up, (2) runs
`docker compose stop` so the agent releases `/dev/ttyACM0`, (3) runs
`docker compose run --rm px4 make px4_fmu-v5_default upload` in the PX4 repo,
(4) runs `docker compose up -d` here, and (5) prints the `ubicoders_ips_debug` echo
command. The **bootloader** is the small program that runs right after the FMU
powers up and accepts new firmware over USB. If the uploader keeps printing
`attempting reboot`, it cannot reach the bootloader: unplug the FMU's USB cable
and plug it back in, and it catches the bootloader during power-up.

**Normal start.** The order does not matter: the client on the FMU retries
every second until the USB port exists, and the launch file restarts the agent
whenever it exits. The usual sequence:

```mermaid
sequenceDiagram
    participant S as IPS server
    participant J as Jetson
    participant F as FMU
    participant Q as Laptop (QGC)
    Note over F: flashed with this build (./flash.sh)
    F->>F: boot: rc.ubicoders_ips prints the case,<br/>starts uxrce_dds_client + ubicoders_ips_debug
    Q->>F: QGC connects over the telemetry radio
    S->>S: ws-ips running, cube visible to the cameras
    J->>J: docker compose up -d (bridge, ips_to_px4, px4_to_ips, agent)
    J-->>F: agent and client connect over USB
    J-->>F: /fmu/in/vehicle_visual_odometry flows
    F->>F: EKF2 starts fusing per the FUSE switches
    F-->>J: /fmu/out/ubicoders_ips_debug flows back
    J-->>S: px4_to_ips: PX4's estimate as the same cube (Zenoh)
    J->>J: ros2 topic echo /fmu/out/ubicoders_ips_debug
    Q->>F: MAVLink Console: listener ubicoders_ips_debug
```

The commands, on the Jetson from this repo:

```bash
docker compose up -d
docker compose logs -f        # [bridge-1], [ips_to_px4-2], [px4_to_ips-3], [agent-4]; the agent logs a session once the FMU is up
docker compose exec onboard /app/entrypoint.sh \
  ros2 topic echo --qos-reliability best_effort /fmu/out/ubicoders_ips_debug
docker compose exec onboard /app/entrypoint.sh \
  ros2 topic hz --qos-reliability best_effort /fmu/out/ubicoders_ips_debug
```

---

## 9. Bench procedure per case

The step-by-step procedure, with the commands and numbers for each case, is
[`PX4-Autopilot/notes/ubicoders_ips/BENCH.md`](../PX4-Autopilot/notes/ubicoders_ips/BENCH.md).
"Bench" means props off, drone carried by hand. In summary:

| Case | Switches | Confirm in `/fmu/out/ubicoders_ips_debug` | By hand | Pass when |
|---|---|---|---|---|
| 0 | `IPS 1`, `HFLOW 1`, `FUSE_IPS 0`, `FUSE_HFLOW 0` | `ekf2_case` 0, all `cs_*` false, blocks 3 to 5 NaN | move the cube; hold the drone up over a textured floor | `ips_seq` rises, `ips_position` follows the cube, `ips_age_us` small and steady; `range_m` and `flow_quality` live |
| 1 | `IPS 1`, `HFLOW 0`, `FUSE_IPS 1`, `FUSE_HFLOW 0` | `ekf2_case` 1; `cs_ev_pos`, `cs_ev_hgt`, `cs_ev_yaw` true; block 4 live | walk, lift, turn (below) | all four checks below pass |
| 2 | `IPS 1`, `HFLOW 1`, `FUSE_IPS 0`, `FUSE_HFLOW 1` | `ekf2_case` 2; `cs_opt_flow` true, `cs_ev_*` false; block 3 live | hold 0.3 m or more over a textured floor, lift, carry forward | `range_m` matches a tape measure; lift gives z down by 0.2; carrying forward moves the block-3 position the same way, with drift |
| 3 | all four `1` | `ekf2_case` 3; `cs_ev_pos`, `cs_ev_hgt`, `cs_ev_yaw`, `cs_opt_flow` true; block 5 live | as case 1, over a textured floor | the case 1 checks pass on block 5 |

The checks for cases 1 and 3 (positions in metres):

| Check | Do | Expect |
|---|---|---|
| Walk test, x | carry the drone 1 m toward the IPS forward side | `ips_position[0]` and the live EKF2 block x rise by about 1.0 |
| Walk test, y | carry it 1 m toward the IPS right side | y rises by about 1.0 |
| Lift test, z | lift it 20 cm | z falls by about 0.2 (down is positive) |
| Yaw and heading | turn it 90° clockwise seen from above | the yaw from `ips_q` rises by 90°, and PX4's attitude (`/fmu/out/vehicle_attitude`) shows the same yaw within a few degrees |
| Delay | read `ips_age_us` | a few milliseconds, steady; see section 11 for what it does and does not tell about `EKF2_EV_DELAY` |

---

## 10. If something does not work

| Symptom | Likely cause | What to do |
|---|---|---|
| No `/fmu/out/*` topics at all on the Jetson | Agent not running, wrong device, the client did not start, or the FMU still runs the older firmware | `docker compose logs` (agent lines), `ls /dev/ttyACM*`, `uxrce_dds_client status` in the console; run `./flash.sh` if the board was never flashed with this build. |
| `/fmu/out/*` topics exist but `ros2 topic echo` prints nothing | Reader asked for reliable delivery | Add `--qos-reliability best_effort`. |
| `ros2 topic echo` says unknown type `px4_msgs/msg/UbicodersIpsDebug`, or the topic does not deserialize | `px4_msgs` not rebuilt from the fork, the workspace not sourced, or the FMU runs a firmware with a different `UbicodersIpsDebug.msg` | Copy the fork's `msg/` into `ros2_ws/src/px4_msgs/msg/`, `docker compose build`; flash the matching firmware. |
| QGC still connects over USB and the agent gets no session | The board boots with `IPS 0` (`SYS_USB_AUTO` 2), or runs an older firmware | Set `IPS 1` in the profile and run `./flash.sh --no-reboot`. |
| `ips_seq` stays 0 | `ips_to_px4` not publishing, wrong `IPS_CUBE_ID`, or the IPS marks the cube not alive | `ros2 topic echo --qos-reliability best_effort /ips/cube_1/pose`, and the `ips_to_px4` log (`no pose`). |
| `ips_age_us` large or growing | The IPS stopped (the cube is hidden), or the link is too slow | Block 1 keeps the last sample while its age grows; check `ips_seq` still rises. Time sync is handled by the client and agent. |
| `ekf2_case` 0 although the boot echo says `fuse ips=1` | EKF2 has no yaw: `ips_q` is NaN (`IPS_SEND_ORIENTATION=0`), and with the magnetometer off nothing else gives a heading, so EV position cannot start | Leave `send_orientation` on; check `ips_q` is not NaN. Also check `ips_seq` rises. |
| `ekf2_case` is 1 although the echo says `hflow=1` | Flow not fused yet: the drone is lower than 8 cm over the floor, the floor has no texture, or `flow_quality` is low | Hold it higher over a textured floor; watch `flow_quality` and `range_m`. |
| `ekf2_hflow_position` moves the wrong way in case 2 | `SENS_FLOW_ROT` does not match how the H-Flow is mounted | Fix the value in the profile, rebuild, flash. |
| Yaw from `ips_q` and PX4's yaw disagree by a constant angle | The cube is not mounted front face to the nose | Remount the cube (section 3). |
| The uploader keeps printing `attempting reboot` | The firmware on the board does not answer the uploader's MAVLink reboot | Unplug and re-plug the FMU's USB cable while it waits. |
| Console over the radio feels slow | 57600 baud radio | Use small counts such as `listener ubicoders_ips_debug 3`. |

---

## 11. What is still open

- **Flash the board.** The FMU still runs the older firmware. Nothing in
  sections 4 to 9 holds until `./flash.sh` has been run.
- **The lever arm.** `EKF2_EV_POS_Z -0.20` (and X, Y 0) is a placeholder.
  Measure the cube centre relative to the FMU in body FRD (BENCH.md), put the
  values into `rc.ubicoders_ips`, rebuild, flash.
- **The delay.** `EKF2_EV_DELAY 5` ms is a placeholder. EKF2 takes each sample
  to be that much older than its `timestamp_sample`. `ips_to_px4` stamps the
  sample when it reaches the Jetson, so the delay EKF2 needs is the IPS's own
  latency before that point (camera exposure, detection, tracking, network,
  bridge). `ips_age_us` measures the hop after the stamp (Jetson to PX4); it
  shows that samples arrive promptly, but it does not contain the IPS latency.
  BENCH.md describes both measurements.
- **Velocity fusion is off.** `send_velocity` is off on the Jetson and
  `EKF2_EV_CTRL` bit 2 is off on PX4; EKF2 derives velocity from the IPS
  position and the IMU. Turning it on needs both, plus a measured velocity
  noise (the 0.01 (m/s)² variance is a placeholder, as is the 0.01 rad²
  orientation variance, which `EKF2_EV_NOISE_MD 1` currently ignores).
- **Position mode is not on the RC switch.** The profile maps channel 7 to
  Stabilized (low) and Offboard (high) only. For the first hover, Position is
  selected from QGC; decide and rehearse how the pilot returns to Stabilized
  (BENCH.md, go/no-go).
- **First flight criteria.** Every bench check of cases 1 and 3 passes; the
  lever arm and delay are measured and in the image; the first hover is in
  case 1, then case 3, in Position mode, at low altitude (about 1 m), with
  the pilot's hand on the Stabilized switch. The full go/no-go list is in
  BENCH.md.
