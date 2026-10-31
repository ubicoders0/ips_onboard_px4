# custom/CubePoses (CubePoses.proto): all cubes resolved in one frame, published
# every frame by ips_track. `cubes` is the roster of every cube seen since start:
# fresh cubes have alive=true, cubes past the alive window stay with alive=false.
# Empty only before the first cube is ever detected.
int32 stamp_sec
uint32 stamp_nanosec
uint64 frame_seq
CubePose[] cubes
