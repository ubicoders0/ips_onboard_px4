"""Critical protobuf -> ROS 1 conversion cases (policy: .claude/skills/minimal-tests).

Run in the image, with ROS and the catkin devel space sourced and the protoc
output on PYTHONPATH (the image sets PYTHONPATH=/app/gen):

    python3 -m pytest -q -p no:cacheprovider /app/catkin_ws/src/ips_ros1_bridge/test

No ROS master is needed.
"""

from io import BytesIO

import pytest
from custom import CubePoses_pb2
from ips_msgs.msg import CubePoses, Mat3

from ips_ros1_bridge.convert import pb_to_ros, protobuf_class


def test_cube_poses_keeps_alive_values_and_defaults_stale_pose():
    frame = CubePoses_pb2.CubePoses(
        stamp_sec=1780951787, stamp_nanosec=15739653, frame_seq=954296, frame="FRU"
    )
    alive = frame.cubes.add(cube_id=0, alive=True, marker_ids=[0, 1, 4], num_cameras=2, residual_rms=0.002)
    alive.position.x, alive.position.y, alive.position.z = -0.009, 0.418, -0.096
    alive.rotation.m.extend([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])
    alive.orientation.w = 1.0
    alive.velocity.z = 0.5
    frame.cubes.add(cube_id=3, alive=False, last_seen_sec=1780951780, last_seen_nanosec=7)

    ros = pb_to_ros(frame, CubePoses)

    assert (ros.stamp_sec, ros.stamp_nanosec, ros.frame_seq) == (1780951787, 15739653, 954296)
    assert ros.frame == "FRU"  # the label is copied as sent
    assert len(ros.cubes) == 2
    a, s = ros.cubes
    assert (a.cube_id, a.alive, a.marker_ids, a.num_cameras) == (0, True, [0, 1, 4], 2)
    assert (a.position.x, a.position.y, a.position.z) == (-0.009, 0.418, -0.096)
    assert len(a.rotation.m) == 9 and a.orientation.w == 1.0 and a.velocity.z == 0.5
    assert (s.cube_id, s.alive, s.last_seen_sec, s.last_seen_nanosec) == (3, False, 1780951780, 7)
    assert s.rotation.m == [] and s.marker_ids == [] and s.orientation.w == 0.0
    ros.serialize(BytesIO())  # every slot holds a value genpy can publish


def test_mat3_float64_array_survives_ros_serialization():
    m = [0.1, -0.2, 0.3, 0.4, 0.5, -0.6, 0.7, 0.8, 0.9]
    buf = BytesIO()
    pb_to_ros(CubePoses_pb2.Mat3(m=m), Mat3).serialize(buf)
    back = Mat3()
    back.deserialize(buf.getvalue())
    assert list(back.m) == m


def test_std_header_stamp_maps_to_ros_time_despite_ros_package_name_clash():
    # geometry_msgs/PoseStamped_pb2 sits beside ROS's own geometry_msgs package;
    # protobuf_class must still find it (convert._graft_protoc_root).
    try:
        pb_cls = protobuf_class("ros2/geometry_msgs/PoseStamped")
    except ImportError:
        pytest.skip("geometry_msgs/std_msgs/builtin_interfaces protos not compiled onto PYTHONPATH")
    from geometry_msgs.msg import PoseStamped

    pb = pb_cls()
    pb.header.stamp.sec, pb.header.stamp.nanosec = 1780951787, 15739653
    pb.header.frame_id = "ips_world"
    ros = pb_to_ros(pb, PoseStamped)
    header = ros.header
    assert (header.stamp.secs, header.stamp.nsecs, header.seq, header.frame_id) == (
        1780951787,
        15739653,
        0,
        "ips_world",
    )


def test_frame_label_defaults_to_rdf_when_absent():
    from ips_ros1_bridge.frames import normalize_label

    assert pb_to_ros(CubePoses_pb2.CubePoses(), CubePoses).frame == ""  # copied as sent
    assert normalize_label(CubePoses_pb2.CubePoses().frame) == "RDF"  # a publisher that predates the field
    assert normalize_label(CubePoses_pb2.CubePoses(frame="fru").frame) == "FRU"
