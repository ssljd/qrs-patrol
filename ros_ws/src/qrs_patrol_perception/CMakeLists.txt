cmake_minimum_required(VERSION 3.0.2)
project(qrs_patrol_perception)

find_package(catkin REQUIRED)
catkin_package()

catkin_install_python(PROGRAMS
  scripts/anomaly_detector_node.py
  scripts/anomaly_scene_player.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
