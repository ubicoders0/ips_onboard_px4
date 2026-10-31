# custom/CubePose (CubePoses.proto): one fused cube pose in the WORLD frame (RDF,
# metres), with a liveness heartbeat. world = R * body + t.
#
# alive=true: fused within the tracker's alive window (default 2 s); the pose
# fields are usable. `velocity` is set only when the tracker runs the `kf` filter.
# alive=false: stale, do NOT use the pose. position/rotation/euler_deg/
# orientation/velocity are unset in the protobuf and arrive here as zeros (and an
# empty rotation.m); only cube_id, alive and last_seen_* are meaningful.
uint32 cube_id             # 0-based: cube k owns marker ids [5k .. 5k+4]
Vec3 position              # cube centre in world, metres; zero when !alive
Mat3 rotation              # R, body->world; empty when !alive
Vec3 euler_deg             # XYZ Euler degrees of R (R = Rx*Ry*Rz); zero when !alive
Quat orientation           # same rotation as a unit quaternion; zero when !alive
int32[] marker_ids         # marker ids that contributed to this fit
uint32 num_cameras         # distinct cameras that contributed
float64 residual_rms       # RMS of per-vote centre disagreement, metres
bool alive                 # fused within the liveness window? false: stale, ignore the pose
int32 last_seen_sec        # wall-clock (epoch) of the last successful fuse
uint32 last_seen_nanosec   # nanosecond part of last_seen_sec
Vec3 velocity              # linear velocity in world, m/s; zero unless the `kf` filter runs and alive
