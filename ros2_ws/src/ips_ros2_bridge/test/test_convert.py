"""ips_ros2_bridge.convert: protobuf -> ROS 2 copy by field name.

Needs the compiled protos (custom.CubePoses_pb2), ips_msgs and rclpy, as in the
bridge image: PYTHONPATH holds /app/gen and /app/ros2_ws/install is sourced.
"""

import array

from custom.CubePoses_pb2 import CubePoses, Mat3
from ips_msgs.msg import CubePoses as RosCubePoses
from ips_msgs.msg import Mat3 as RosMat3
from rclpy.serialization import deserialize_message, serialize_message

from ips_ros2_bridge.convert import proto_to_ros


def test_alive_and_stale_cubes_convert_to_ips_msgs():
    pb = CubePoses(stamp_sec=1780951787, stamp_nanosec=15739653, frame_seq=954296, frame="FRD")
    alive = pb.cubes.add(
        cube_id=0, alive=True, marker_ids=[0, 3], num_cameras=2, residual_rms=0.001,
        last_seen_sec=1780951787, last_seen_nanosec=15739653,
    )
    alive.position.x, alive.position.y, alive.position.z = -0.009, 0.418, -0.096
    alive.orientation.x, alive.orientation.y = 0.066, 0.008
    alive.orientation.z, alive.orientation.w = 0.016, 0.998
    alive.rotation.m.extend([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])
    pb.cubes.add(cube_id=1, alive=False, last_seen_sec=1780951700, last_seen_nanosec=5)

    ros = proto_to_ros(pb, RosCubePoses)

    assert (ros.stamp_sec, ros.stamp_nanosec, ros.frame_seq) == (1780951787, 15739653, 954296)
    assert ros.frame == "FRD"
    assert len(ros.cubes) == 2
    a, s = ros.cubes
    assert (a.cube_id, a.alive, a.num_cameras, a.residual_rms) == (0, True, 2, 0.001)
    assert (a.position.x, a.position.y, a.position.z) == (-0.009, 0.418, -0.096)
    o = a.orientation
    assert (o.x, o.y, o.z, o.w) == (0.066, 0.008, 0.016, 0.998)
    assert list(a.marker_ids) == [0, 3] and len(a.rotation.m) == 9
    # stale cube: only id, alive and last_seen_*; unset pose fields stay ROS defaults
    assert (s.cube_id, s.alive, s.last_seen_sec, s.last_seen_nanosec) == (1, False, 1780951700, 5)
    assert len(s.rotation.m) == 0 and len(s.marker_ids) == 0
    assert (s.position.x, s.orientation.w, s.velocity.z) == (0.0, 0.0, 0.0)


def test_mat3_float64_array_survives_ros_serialization():
    m = [0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0]

    ros = proto_to_ros(Mat3(m=m), RosMat3)
    back = deserialize_message(serialize_message(ros), RosMat3)

    assert isinstance(ros.m, array.array) and ros.m.typecode == "d"
    assert list(back.m) == m


def test_frame_label_defaults_to_rdf_when_absent():
    from ips_ros2_bridge.frames import normalize_label

    assert proto_to_ros(CubePoses(), RosCubePoses).frame == ""  # copied as sent
    assert normalize_label(CubePoses().frame) == "RDF"  # a publisher that predates the field
    assert normalize_label(CubePoses(frame="fru").frame) == "FRU"
