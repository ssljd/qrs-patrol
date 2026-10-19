# P01 patrol mission contract

The mission layer owns the versioned `map`-frame route and persistent state machine.
The integrated system uses that contract with `navigation_backend=move_base`, so the
same task layer now drives the PPO quadruped through `/p01/cmd_vel_nav`.

## Route schema

Every waypoint has a stable `id`, target `x`, `y`, `yaw`, inspection duration,
required flag, retry budget, navigation timeout and final failure policy. A
required waypoint may use `return` or `safe_stop`, but validation rejects
`on_failure: skip`, so it cannot disappear silently from a mission report.

The kinematic baseline route is `configs/experiments/warehouse_route.yaml`; each production PPO
route is owned by its `qrs_patrol_bringup/scenes/industrial/<scene>/patrol_route.yaml`
bundle. A persisted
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
| `/qrs_anymal/cmd_vel_m0` | `geometry_msgs/Twist` | output | Kinematic regression motion command |
| `/move_base` | `move_base_msgs/MoveBaseAction` | input/output | Global/local navigation action |
| `/p01/cmd_vel_nav` | `geometry_msgs/Twist` | output | DWA command consumed by the PPO limiter |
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

With the direct backend, the mission remains a kinematic regression baseline. With
the move_base backend, the state machine submits map-frame goals, accepts
arrival only when AMCL satisfies the route position and heading tolerances,
cancels stale planner output immediately, and clears move_base costmaps before
an allowed retry. Formal batch `20261016-r6` completed all four required
checkpoints through the PPO-to-Gazebo path with no retries or safe stop.
