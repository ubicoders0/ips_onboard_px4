# One fused cube pose in the IPS world frame (mirror of swarmbotix.custom.CubePose).
# World frame: the board frame, RDF (+x right, +y down, +z forward), metres,
# unless the enclosing CubePoses.frame names another convention (FRD, FRU): then
# ips_track has relabelled the axes of world and body alike. Body frame in RDF:
# origin at the cube centre, +X toward the RIGHT face, +Y toward the BACK face,
# +Z toward the blank BOTTOM face; world = R * body + t.
#
# alive=true: fused within the tracker's alive window (default 2 s); the pose
# fields are usable. alive=false: stale, do NOT use the pose; only cube_id,
# alive and last_seen_* are meaningful. Unset source fields arrive here as zeros
# (rotation.m empty), so always check alive first.
uint32 cube_id              # 0-based: cube k owns marker ids [5k .. 5k+4]
Vec3 position               # cube centre in world, metres; zeros when !alive
Mat3 rotation               # R, body->world; empty when !alive
Vec3 euler_deg              # XYZ Euler degrees of R (R = Rx*Ry*Rz); zeros when !alive
Quat orientation            # same rotation as a unit quaternion; zeros when !alive
int32[] marker_ids          # marker ids that contributed to this fit
uint32 num_cameras          # distinct cameras that contributed
float64 residual_rms        # RMS of per-vote centre disagreement, metres
bool alive                  # fused within the liveness window? false: stale, ignore the pose
int32 last_seen_sec         # wall-clock (epoch) of the last successful fuse
uint32 last_seen_nanosec    # nanosecond part of last_seen_sec
Vec3 velocity               # cube-centre linear velocity in world, m/s; only from the
                            # tracker's kf filter, zeros otherwise and when !alive
