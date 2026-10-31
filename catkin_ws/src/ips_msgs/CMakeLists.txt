cmake_minimum_required(VERSION 3.0.2)
project(ips_msgs)

# ROS 1 mirrors of messages/custom/*.proto (ws-ips). Keep the .msg files in
# step with the .proto files: same names, field names and field order.
find_package(catkin REQUIRED COMPONENTS message_generation)

add_message_files(
  FILES
  Vec3.msg
  Quat.msg
  Mat3.msg
  MarkerDetection.msg
  MarkerDetections.msg
  CubePose.msg
  CubePoses.msg
)

generate_messages()

catkin_package(CATKIN_DEPENDS message_runtime)
