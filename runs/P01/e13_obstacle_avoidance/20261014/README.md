# P01 E13 M0 formal result — 2026-10-14

The formal run used project commit `b929440`, the E11 `20261013` map, ROS
Noetic, Gazebo 11, move_base 1.17.3, GlobalPlanner and DWAPlannerROS.

- All 10 frozen episodes were present: five scenarios repeated twice.
- All 8 traversable episodes succeeded: route completion was `100%` against
  the frozen `90%` minimum.
- No episode had a physical footprint collision: `0%` against the `8%`
  maximum.
- Maximum local replanning latency was `0.102 s` against the `1.0 s` maximum.
- Both complete-blockage episodes ended in `safe_stop` with final command
  speed `0.0 m/s`.
- Normal, failure, and recovery records were all present; rosdep, catkin,
  roslaunch and the independent audit all returned status `0`.

`minimum_clearance_m` is measured to the configured footprint after applying
the additional 0.02 m evaluation margin. Its minimum was `-0.00674 m`, which
corresponds to `0.01326 m` physical separation and therefore is not a
collision. The narrow-passage physical clearance was at least `0.24847 m` and
the slow-crossing-obstacle physical clearance was at least `0.28472 m`.

Raw per-episode metrics, copied planner configuration, map, dependency/build
logs and the independent audit are under `evidence/` locally. Large evidence
remains ignored by Git; this summary is the versioned result record.

This is an M0 navigation result. AMCL consumes the E11 bounded-noise odometry,
and the E11 adapter applies planar velocity commands kinematically. It does
not establish legged dynamics, M1 state estimation, or PPO-to-Gazebo control.
