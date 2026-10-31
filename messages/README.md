# messages

Verbatim copies of the two payload messages the IPS pipeline carries over Zenoh.
The source of truth is https://github.com/ubicoders/ws-ips `messages/custom/`;
when that repository changes a `.proto`, copy it here again and rebuild the
image (`docker compose build`).

The `Dockerfile` compiles every `.proto` under this directory with `protoc`
(from `grpcio-tools`), using this directory as the include root
(`CubePoses.proto` imports `custom/MarkerDetections.proto`). The generated
Python modules land in `/app/gen` inside the image (`custom/CubePoses_pb2.py`
and so on), which is where the bridge decodes incoming samples. The ROS 1
message package `catkin_ws/src/ips_msgs/` mirrors these files one to one by
message and field name; keep the two in step (see "Update the messages when
ws-ips changes" in the root README).

| File | Messages | Published by (ws-ips) | Zenoh key |
|---|---|---|---|
| `custom/MarkerDetections.proto` | `Vec3`, `Quat`, `MarkerDetection`, `MarkerDetections` | `ips_detect` | `<device>/ws_ips/ips_detect-sbNN/zenoh/markers` |
| `custom/CubePoses.proto` | `Mat3`, `CubePose`, `CubePoses` | `ips_track` | `<device>/ws_ips/ips_track/zenoh/cube_poses` |
