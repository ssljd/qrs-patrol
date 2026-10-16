cmake_minimum_required(VERSION 3.0.2)
project(qrs_patrol_navigation)

find_package(catkin REQUIRED)
catkin_package()

catkin_install_python(PROGRAMS
  scripts/patrol_node.py
  scripts/experiments/e11_m0_motion_adapter.py
  scripts/experiments/e13_obstacle_probe.py
  scripts/experiments/e15_patrol_probe.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
