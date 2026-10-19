# P01 navigation interface

The kinematic baseline establishes the ROS navigation coordinate chain without claiming a
legged state estimator:

```text
map --GMapping/AMCL--> odom --M0 noisy simulator odometry--> base_footprint
                                                        --> base_link
```

## M0 topics

| Topic | Type | Publisher | Consumer |
|---|---|---|---|
| `/qrs_anymal/cmd_vel_m0` | `geometry_msgs/Twist` | trajectory probe | M0 motion adapter |
| `/qrs_anymal/ground_truth_odom` | `nav_msgs/Odometry` | M0 motion adapter | independent evaluator only |
| `/qrs_anymal/odom` | `nav_msgs/Odometry` | M0 motion adapter | GMapping/AMCL diagnostics |
| `/qrs_anymal/scan` | `sensor_msgs/LaserScan` | Gazebo LiDAR | GMapping/AMCL |
| `/map` | `nav_msgs/OccupancyGrid` | GMapping or map_server | AMCL/RViz |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | AMCL | evaluator/RViz |

The ground-truth topic must never feed GMapping, AMCL, a planner, or a policy.
The M0 adapter applies deterministic bounded colored noise before publishing
`odom → base_footprint`. It also moves the model kinematically, so this baseline only
validates mapping and localization. It does not prove foot contact, leg
odometry, dynamic stability, or PPO control.

## Integrated navigation

The production path implements the dynamic chain that M0 intentionally leaves open:

```text
map --AMCL/LiDAR--> odom --contact-foot odometry + IMU yaw--> base_footprint
move_base/DWA --/p01/cmd_vel_nav--> limiter/gait adapter --> PPO --> 12 joint controllers
```

The locomotion node owns `odom → base_footprint`; AMCL owns `map → odom`.
The leg estimator uses named joint states, four contact sensors and IMU, while
AMCL corrects drift using `/qrs_anymal/scan`. The policy node never subscribes
to `/gazebo/model_states`; that topic is restricted to the independent patrol
probe.

The production DWA configuration is holonomic because the quadruped policy has
validated forward, reverse and lateral commands. Its output is bounded by
`configs/runtime/locomotion.yaml` before becoming part of the policy observation.
Mission arrival is independently checked against the versioned map-frame route
tolerances, and failed action retries clear move_base costmaps before replanning.
Formal evidence is under `runs/P01/e15_patrol/20261016-r6/evidence/`.
