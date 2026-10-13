# P01 catkin source space

E09 establishes three ROS Noetic packages:

- `qrs_patrol_description`: redistributable primitive quadruped URDF/Xacro,
  E08-compatible joint names, transmissions, IMU, LiDAR and RGB-D sensors.
- `qrs_patrol_control`: joint-state and twelve effort-position controllers.
- `qrs_patrol_bringup`: flat Gazebo world and the unified E09 launch file.

`qrs_patrol_navigation` and `qrs_patrol_mission` remain future E11～E13 work.
E10 will validate the complete TF tree, topic frequencies, timestamps, sensor
directions and rosbag replay; the E09 sensor check only proves that each target
sensor publishes and that their combined load keeps real-time factor ≥0.8.

Use the repository entry point for a reproducible headless build and test:

```bash
make e09-preflight BATCH_ID=20261013
```

After a successful run, display the robot and live sensors with:

```bash
source /opt/ros/noetic/setup.bash
source ../../../../tmp/e09-formal-20261013/catkin-devel/setup.bash
roslaunch qrs_patrol_bringup e09_minimal_world.launch gui:=true
```

The relative `tmp` path above assumes the command runs from `ros_ws/src`; from
the repository root use `../../tmp/e09-formal-20261013/catkin-devel/setup.bash`.
Set `ROS_HOME`, `ROS_LOG_DIR`, and `GAZEBO_LOG_PATH` to subdirectories of the
workspace `tmp/` when collecting additional manual evidence.
