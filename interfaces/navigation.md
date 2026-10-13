# P01 navigation interface

E11 M0 establishes the ROS navigation coordinate chain without claiming a
legged state estimator:

```text
map --GMapping/AMCL--> odom --M0 noisy simulator odometry--> base_footprint
                                                        --> base_link
```

## M0 topics

| Topic | Type | Publisher | Consumer |
|---|---|---|---|
| `/qrs_anymal/cmd_vel_m0` | `geometry_msgs/Twist` | E11 trajectory probe | M0 motion adapter |
| `/qrs_anymal/ground_truth_odom` | `nav_msgs/Odometry` | M0 motion adapter | independent evaluator only |
| `/qrs_anymal/odom` | `nav_msgs/Odometry` | M0 motion adapter | GMapping/AMCL diagnostics |
| `/qrs_anymal/scan` | `sensor_msgs/LaserScan` | Gazebo LiDAR | GMapping/AMCL |
| `/map` | `nav_msgs/OccupancyGrid` | GMapping or map_server | AMCL/RViz |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | AMCL | evaluator/RViz |

The ground-truth topic must never feed GMapping, AMCL, a planner, or a policy.
The M0 adapter applies deterministic bounded colored noise before publishing
`odom → base_footprint`. It also moves the model kinematically, so E11 M0 only
validates mapping and localization. It does not prove foot contact, leg
odometry, dynamic stability, or PPO control.

## M1 boundary

M1 must replace the M0 adapter with an estimator using IMU, joint/contact or
leg odometry and scan matching. The estimator owns `odom → base_footprint`;
AMCL continues to own `map → odom`. There must be exactly one publisher for
each transform. E15 must replace `/qrs_anymal/cmd_vel_m0` with the limited
navigation command consumed by the PPO locomotion node.
