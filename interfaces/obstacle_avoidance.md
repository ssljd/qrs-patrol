# Obstacle-avoidance contract

The five obstacle scenarios and their visualization command are indexed in
[`docs/SCENARIOS.md`](../docs/SCENARIOS.md).

The obstacle baseline adds a ROS1 `move_base` navigation layer above the M0 localization
baseline. The global planner is `global_planner/GlobalPlanner`; the local
planner is `dwa_local_planner/DWAPlannerROS`. Planner velocity output is
remapped from `cmd_vel` to `/qrs_anymal/cmd_vel_m0`.

## Frames and inputs

- Global frame: `map`.
- Local costmap frame: `odom`.
- Robot frame: `base_footprint`.
- Odometry: `/qrs_anymal/odom`.
- Obstacle observations: `/qrs_anymal/scan`, frame `lidar_link`.
- Costmap footprint: `[-0.42, ±0.25] × [0.42, ±0.25]` metres.
- Costmap update/control frequency: 10 Hz; transform tolerance: 0.5 s.

The local and global obstacle layers both mark and raytrace-clear LiDAR
observations. Both use a 0.22 m inflation radius. DWA is limited to 0.35 m/s
linear and 0.8 rad/s angular speed, with acceleration limits of 0.7 m/s² and
1.6 rad/s².

## Frozen experiment

`configs/experiments/obstacle_scenarios.yaml` defines five scenarios, each repeated
twice: unobstructed baseline, one static obstacle, a narrow passage, a slow
crossing obstacle, and complete blockage. Every episode records collision,
minimum signed safety-envelope clearance, stop count, local replanning latency,
path length, detour time, final command speed, goal distance and outcome.

Acceptance requires at least 90% completion among traversable episodes, no
more than 8% collision episodes, local replanning within 1 s, and a final
command speed no greater than 0.02 m/s for complete blockage. Normal,
failure, and recovery records must all be present.

Collision evaluation rotates the same polygon used by `costmap_2d` into the
Gazebo ground-truth pose and tests it against each injected obstacle. The
reported clearance additionally subtracts the frozen 0.02 m evaluation
margin; a negative value inside that margin is not a physical collision.
Ground truth is used only by this evaluator; it is not connected to AMCL or
either planner.

## Capability boundary

This remains an M0 navigation experiment. The kinematic adapter applies planar
velocity commands kinematically and generates bounded noisy odometry. This
protocol does not prove legged dynamics, an M1 state estimator, or production
PPO-to-Gazebo control.
