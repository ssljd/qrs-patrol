cmake_minimum_required(VERSION 3.0.2)
project(qrs_patrol_description)

find_package(catkin REQUIRED)
catkin_package()

install(DIRECTORY urdf models
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
