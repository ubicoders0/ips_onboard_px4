# messages

Verbatim copies of the two payload messages the IPS pipeline carries over Zenoh.
The source of truth is https://github.com/ubicoders/ws-ips `messages/custom/`;
when that repository changes a `.proto`, copy it here again and rebuild.

`build.rs` runs `prost-build` on `custom/*.proto` with this directory as the
include root (`CubePoses.proto` imports `custom/MarkerDetections.proto`), so
the crate builds from a bare clone before any `sb` command has run.

The `messages:` entry of `sb.workspace.yaml` makes `sb install .` import the same
two files into the local sb vault (`~/.swarmbotix/messages/ros2/message_definitions/custom/`).
That copy is for the sb tooling only: `sb io` needs the type to generate
`swarmbotix_io/`, and `sb topic listen` decodes frames against it.

| File | Messages | Published by (ws-ips) | Zenoh key |
|---|---|---|---|
| `custom/MarkerDetections.proto` | `Vec3`, `Quat`, `MarkerDetection`, `MarkerDetections` | `ips_detect` | `<device>/ws_ips/ips_detect-sbNN/zenoh/markers` |
| `custom/CubePoses.proto` | `Mat3`, `CubePose`, `CubePoses` | `ips_track` | `<device>/ws_ips/ips_track/zenoh/cube_poses` |

Keep this folder flat: a `messages/<style>/message_definitions/` layout would make
every `sb` command run inside the repository treat it as the vault.
