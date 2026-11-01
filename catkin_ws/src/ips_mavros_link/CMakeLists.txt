cmake_minimum_required(VERSION 3.0.2)
project(ips_mavros_link)

# Pure Python: the package src/ips_mavros_link (setup.py), the `ips_to_mavros`
# script that `rosrun ips_mavros_link ips_to_mavros` starts, and launch/.
find_package(catkin REQUIRED)

catkin_python_setup()

catkin_package()

catkin_install_python(PROGRAMS scripts/ips_to_mavros
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
