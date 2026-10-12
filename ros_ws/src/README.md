# P01 catkin source space

ROS packages will be added incrementally after the robot model is selected:

- `qrs_patrol_description`
- `qrs_patrol_bringup`
- `qrs_patrol_control`
- `qrs_patrol_navigation`
- `qrs_patrol_mission`

The current host has the ROS Noetic navigation baseline installed, including
`move_base`, `map_server`, `amcl`, `slam_gmapping`, `tf2_tools`,
`robot_localization`, `ros_control`, and `ros_controllers`. A `roscore` smoke
test also passes. Do not claim E09～E13 complete until the robot-specific ROS
packages above exist and a robot navigation/SLAM smoke launch passes.
