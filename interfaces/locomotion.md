# P01 locomotion contract

- Navigation input: `/p01/cmd_vel_nav`, `geometry_msgs/Twist`.
- Limited command: `/p01/cmd_vel_limited`, with freshness and bounds checks.
- Policy observation: fixed joint/IMU/contact/previous-action order, units, clipping and history.
- Policy action: fixed joint order, zero position, direction, scale, controller mode and safe range.
- Safety: `/p01/locomotion/enable` and `/p01/safe_stop` must remain independent of training code.

Exact tensor shapes and frequencies remain unresolved until the P01 baseline is frozen.
