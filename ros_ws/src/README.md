# P01 catkin source space

The complete industrial, Gazebo/RViz and Isaac Gym scene catalog is maintained
in [`docs/SCENARIOS.md`](../../docs/SCENARIOS.md).

Production packages use functional launch and configuration names. Stage-named
assets are retained only inside package-level `experiments/` directories.

E09 establishes three ROS Noetic packages:

- `qrs_patrol_description`: pinned BSD-3-Clause ANYmal C assets plus a QRS
  wrapper with E08-compatible joint names, transmissions, IMU, LiDAR and RGB-D
  sensors. The original primitive Xacro remains as a fallback.
- `qrs_patrol_control`: joint-state and twelve effort-position controllers.
- `qrs_patrol_bringup`: self-contained production bundles under
  `scenes/industrial/<scene>/`, reusable worlds under `scenes/functional/`, isolated
  acceptance worlds under `worlds/experiments/`, and shared simulation launch files.

E11 adds `qrs_patrol_navigation` with a GMapping/AMCL M0 baseline, a mapping
room and an explicitly bounded noisy simulator-odometry adapter. E12 extends
the same package with a fixed-route patrol state machine, persistent progress,
pause/resume services and restart recovery. E13 adds move_base, a DWA local
planner, LiDAR obstacle/inflation layers, frozen obstacle scenarios and an
RViz planner view. E10 adds a landmark world, a reference path, staged RViz displays, complete TF
and timestamp checks, and live-to-rosbag-to-replay validation. It does not add
the `map -> odom -> base_link` localization chain; that remains E11 work.

E16 adds `qrs_patrol_system`. Its launch file is the final composition layer:
it wraps the accepted E15 runtime with typed raw/guarded I/O, health and
resource supervision, latched safe-stop, bounded explicit recovery, and
opt-in fault injection. Algorithm parameters remain in their owning packages.

Use the repository entry point for a reproducible headless build and test:

```bash
make gazebo-validate BATCH_ID=20261013
make sensors-validate BATCH_ID=20261013
make navigation-validate BATCH_ID=20261013
make mission-validate BATCH_ID=20261013 NAVIGATION_BATCH_ID=20261013
make obstacle-validate BATCH_ID=20261014 NAVIGATION_BATCH_ID=20261013
make locomotion-validate BATCH_ID=20261016-r5
make terrain-validate BATCH_ID=20261016-r5 M0_BATCH_ID=20261016-r5
make integrated-patrol-validate BATCH_ID=20261016-r6 M0_BATCH_ID=20261016-r5 TERRAIN_BATCH_ID=20261016-r5
make safety-validate BATCH_ID=<new-batch> M0_BATCH_ID=20261016-r5 TERRAIN_BATCH_ID=20261016-r5 PATROL_BATCH_ID=20261016-r6
make benchmark-validate BATCH_ID=<new-batch>
```

After a successful run, display the robot and live sensors with:

```bash
source /opt/ros/noetic/setup.bash
source ../../../../tmp/e09-formal-20261013/catkin-devel/setup.bash
roslaunch qrs_patrol_bringup simulation.launch gui:=true
```

For E10, use `sensor_validation.launch gui:=true rviz:=true` and enable the
numbered RViz displays one at a time. Use `sensor_replay.launch`
before playing the recorded bag when reviewing replay evidence.

For E11 M0, create and save a map with `mapping.launch`, then load that
YAML with `localization.launch map_file:=<MAP_YAML>`. Both launch files
accept `gui:=true rviz:=true`. The kinematic adapter bypasses the legs and is
not an M1 state estimator or PPO controller; see `interfaces/navigation.md`.

For E12, launch `kinematic_patrol.launch` with explicit map, route, progress, event
log and summary paths. Select `start_mode:=start` for a new task or
`start_mode:=resume` for a route-hash-checked checkpoint recovery; see
`interfaces/mission.md`.

For E13, launch `obstacle_validation.launch` with explicit map, protocol
and results paths. It starts AMCL, move_base/DWA, the scenario probe and,
optionally, `navigation.rviz`; see
`interfaces/obstacle_avoidance.md`.

For the final production program accepted by E16 and E17, use the
repository-level one-command launcher:

```bash
make system
```

It starts ANYmal C, the PPO controller, contact-foot odometry, AMCL,
move_base/DWA, the four-checkpoint mission, anomaly detection, guarded I/O,
health supervision, Gazebo and RViz. Runtime output is kept under the
workspace-level `tmp/system/` directory. Production and regression visualization
commands are maintained only in [`docs/SCENARIOS.md`](../../docs/SCENARIOS.md).
The current system-level results are E16 `20261018-r1` and E17 M0
`20261018-r1`; see
[`docs/ACCEPTANCE.md`](../../docs/ACCEPTANCE.md) from the repository root.

The relative `tmp` path above assumes the command runs from `ros_ws/src`; from
the repository root use `../../tmp/e09-formal-20261013/catkin-devel/setup.bash`.
Set `ROS_HOME`, `ROS_LOG_DIR`, and `GAZEBO_LOG_PATH` to subdirectories of the
workspace `tmp/` when collecting additional manual evidence.
