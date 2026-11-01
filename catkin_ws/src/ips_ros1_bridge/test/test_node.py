"""ips_ros1_bridge.node.Bridge: the label check and the output frame, without
publishing. Needs rospy, tf2_ros and the compiled protos (run in the image, as
test_convert.py); no ROS master: nothing here creates a publisher.
"""

from custom import CubePoses_pb2

from ips_ros1_bridge.node import ENU_FRAME, FRD_FRAME, UNKNOWN_FRAME_COUNT, Bridge


def test_unknown_label_gives_no_output_and_is_counted():
    bridge = Bridge(enu=True)
    assert bridge._cube_label(CubePoses_pb2.CubePoses(frame="ENU")) is None
    assert bridge._cube_label(CubePoses_pb2.CubePoses(frame="ENU")) is None
    assert bridge._counts[UNKNOWN_FRAME_COUNT] == 2
    assert bridge._cube_label(CubePoses_pb2.CubePoses(frame="")) == "RDF"
    assert bridge._cube_label(CubePoses_pb2.CubePoses(frame="FRU")) == "FRU"
    assert bridge._counts[UNKNOWN_FRAME_COUNT] == 2


def test_fru_input_in_both_output_modes():
    # Live server: FRU, cube 0.3 m above the origin, level, facing forward.
    p_fru, q_fru = (1.0, 2.0, 0.3), (0.0, 0.0, 0.0, 1.0)
    frd = Bridge(enu=False)
    assert frd._world == FRD_FRAME
    assert frd._to_output("FRU", p_fru, q_fru) == ((1.0, 2.0, -0.3), (0.0, 0.0, 0.0, 1.0))
    enu = Bridge(enu=True)
    assert enu._world == ENU_FRAME
    p, q = enu._to_output("FRU", p_fru, q_fru)
    assert p == (2.0, 1.0, 0.3)  # up is positive in ENU
    s = 0.5 ** 0.5
    assert max(abs(a - b) for a, b in zip(q, (0.0, 0.0, -s, -s))) < 1e-12  # yaw +90 deg
