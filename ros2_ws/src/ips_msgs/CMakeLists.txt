cmake_minimum_required(VERSION 3.8)
project(ips_msgs)

# ROS 2 mirrors of the ws-ips protobuf messages in messages/custom/*.proto
# (same message names, field names and field order). ips_bridge converts the
# protobuf frames it receives over Zenoh into these by field name.

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Vec3.msg"
  "msg/Quat.msg"
  "msg/Mat3.msg"
  "msg/MarkerDetection.msg"
  "msg/MarkerDetections.msg"
  "msg/CubePose.msg"
  "msg/CubePoses.msg"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
