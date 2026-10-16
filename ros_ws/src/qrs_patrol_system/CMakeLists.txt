cmake_minimum_required(VERSION 3.0.2)
project(qrs_patrol_system)

find_package(catkin REQUIRED)
catkin_package()

catkin_install_python(PROGRAMS
  scripts/e16_fault_probe.py
  scripts/fault_io_guard_node.py
  scripts/system_health_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
