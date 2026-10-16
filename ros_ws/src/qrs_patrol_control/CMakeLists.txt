cmake_minimum_required(VERSION 3.0.2)
project(qrs_patrol_control)

find_package(catkin REQUIRED)
catkin_package()

catkin_install_python(PROGRAMS
  scripts/demo_command_node.py
  scripts/locomotion_policy_node.py
  scripts/experiments/e15_locomotion_probe.py
  scripts/experiments/e15_terrain_probe.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
