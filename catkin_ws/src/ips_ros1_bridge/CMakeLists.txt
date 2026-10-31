cmake_minimum_required(VERSION 3.0.2)
project(ips_ros1_bridge)

# Pure Python: the package src/ips_ros1_bridge (setup.py) and the `bridge`
# script that `rosrun ips_ros1_bridge bridge` starts.
find_package(catkin REQUIRED)

catkin_python_setup()

catkin_package()

catkin_install_python(PROGRAMS scripts/bridge
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
