# custom/MarkerDetections (MarkerDetections.proto): all markers seen in one frame
# of ONE camera. Published every frame; `markers` is empty when nothing was
# detected (heartbeat).
int32 stamp_sec
uint32 stamp_nanosec
string camera          # instance, e.g. "sb00"
uint64 frame_seq
MarkerDetection[] markers
