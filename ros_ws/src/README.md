# P01 catkin source space

E09 establishes three ROS Noetic packages:

- `qrs_patrol_description`: redistributable primitive quadruped URDF/Xacro,
  E08-compatible joint names, transmissions, IMU, LiDAR and RGB-D sensors.
- `qrs_patrol_control`: joint-state and twelve effort-position controllers.
- `qrs_patrol_bringup`: flat Gazebo world and the unified E09 launch file.

`qrs_patrol_navigation` and `qrs_patrol_mission` remain future E11～E13 work.
E10 adds a landmark world, a reference path, staged RViz displays, complete TF
and timestamp checks, and live-to-rosbag-to-replay validation. It does not add
the `map -> odom -> base_link` localization chain; that remains E11 work.

Use the repository entry point for a reproducible headless build and test:

```bash
make e09-preflight BATCH_ID=20261013
make e10-validate BATCH_ID=20261013
```

After a successful run, display the robot and live sensors with:

```bash
source /opt/ros/noetic/setup.bash
source ../../../../tmp/e09-formal-20261013/catkin-devel/setup.bash
roslaunch qrs_patrol_bringup e09_minimal_world.launch gui:=true
```

For E10, use `e10_sensor_validation.launch gui:=true rviz:=true` and enable the
numbered RViz displays one at a time. Use `e10_replay_visualization.launch`
before playing the recorded bag when reviewing replay evidence.

The relative `tmp` path above assumes the command runs from `ros_ws/src`; from
the repository root use `../../tmp/e09-formal-20261013/catkin-devel/setup.bash`.
Set `ROS_HOME`, `ROS_LOG_DIR`, and `GAZEBO_LOG_PATH` to subdirectories of the
workspace `tmp/` when collecting additional manual evidence.
