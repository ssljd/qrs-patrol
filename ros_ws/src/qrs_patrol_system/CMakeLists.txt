cmake_minimum_required(VERSION 3.0.2)
project(qrs_patrol_system)

find_package(catkin REQUIRED)
catkin_package()

catkin_install_python(PROGRAMS
  scripts/fault_io_guard_node.py
  scripts/system_health_node.py
  scripts/experiments/fault_probe.py
  scripts/experiments/benchmark_episode_probe.py
  scripts/experiments/benchmark_continuous_probe.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
