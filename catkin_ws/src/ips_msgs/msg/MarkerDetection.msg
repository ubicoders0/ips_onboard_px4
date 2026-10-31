# custom/MarkerDetection (MarkerDetections.proto): one detected marker, in the
# camera optical frame (RDF: +x right, +y down, +z forward).
int32 id               # dictionary id
string family          # e.g. "april0 (AprilTag 36h11)" / "aruco0 (ArUco 4x4_250)"
Vec3 position          # marker centre, metres
Quat orientation       # canonical orientation
Vec3 euler_deg         # XYZ Euler degrees (convenience)
float64 distance       # straight-line distance to the centre, metres
