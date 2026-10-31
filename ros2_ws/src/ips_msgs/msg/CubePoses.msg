# All cubes resolved in one frame (mirror of swarmbotix.custom.CubePoses).
# cubes is the roster of every cube seen since start: fresh cubes have
# alive=true, cubes past the alive window stay with alive=false (an explicit
# "stopped" heartbeat). Empty only before the first cube is ever detected.
int32 stamp_sec
uint32 stamp_nanosec
uint64 frame_seq
CubePose[] cubes
