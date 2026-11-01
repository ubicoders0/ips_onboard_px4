# All cubes resolved in one frame (mirror of swarmbotix.custom.CubePoses).
# cubes is the roster of every cube seen since start: fresh cubes have
# alive=true, cubes past the alive window stay with alive=false (an explicit
# "stopped" heartbeat). Empty only before the first cube is ever detected.
int32 stamp_sec
uint32 stamp_nanosec
uint64 frame_seq
CubePose[] cubes
# Axis convention of every pose in cubes, as named in ips_track's
# output_frame.yaml: "RDF" (the board frame, the default), "FRD" or "FRU".
# Empty from a publisher that predates the field: read it as "RDF".
string frame
