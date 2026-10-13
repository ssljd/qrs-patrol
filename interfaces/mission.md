# P01 E12 patrol mission contract

E12 consumes the E11 localization chain and executes a versioned route in the
`map` frame. The M0 command output remains `/qrs_anymal/cmd_vel_m0`; it must be
replaced by the limited locomotion command when E15 connects the PPO policy.

## Route schema

Every waypoint has a stable `id`, target `x`, `y`, `yaw`, inspection duration,
required flag, retry budget, navigation timeout and final failure policy. A
required waypoint may use `return` or `safe_stop`, but validation rejects
`on_failure: skip`, so it cannot disappear silently from a mission report.

The versioned route is `configs/e12_warehouse_route.yaml`. A persisted
checkpoint contains its SHA-256; resume is refused if the selected route has
changed since the checkpoint was written.

## State and control interfaces

```text
INIT -> NAVIGATE -> ARRIVED -> INSPECT -> NEXT -> FINISHED
            |                              ^
            +-> RETRY ---------------------+
            +-> SKIP ----------------------+
            +-> RETURN -> SAFE_STOP

active state <-> PAUSED
```

| Name | Type | Direction | Purpose |
|---|---|---|---|
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | input | Map-frame localization estimate |
| `/qrs_anymal/cmd_vel_m0` | `geometry_msgs/Twist` | output | E11 M0 planar motion command |
| `/p01/patrol/state` | `std_msgs/String` | output, latched | JSON state, current index, waypoint and retry count |
| `/p01/patrol/target` | `geometry_msgs/PoseStamped` | output, latched | Current map-frame checkpoint target |
| `/p01/patrol/pause` | `std_srvs/Trigger` | service | Stop and persist the active state |
| `/p01/patrol/resume` | `std_srvs/Trigger` | service | Continue the persisted active state |
| `/p01/patrol/restart_from_beginning` | `std_srvs/Trigger` | service | Reset progress to checkpoint zero |

Process restart behavior is selected with `start_mode:=start` or
`start_mode:=resume`. Resume verifies the route identity and starts at the
persisted `current_index`; already completed waypoint records remain intact.

## Evidence fields

Every processed waypoint records the goal pose, actual arrival pose, position
and heading error, elapsed time, retry count, inspection result, failure reason,
required flag and outcome. The mission summary recomputes route completion from
successful waypoint records and separately reports whether every required
checkpoint completed.

E12 M0 proves route orchestration and recovery over the E11 kinematic adapter.
It does not prove legged odometry, dynamic walking, obstacle avoidance or the
E15 PPO-to-Gazebo command path.
