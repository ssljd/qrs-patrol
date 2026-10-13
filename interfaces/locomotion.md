# P01 locomotion contract

This is the frozen E08 interface for the DR2 seed-2 `model_300.pt` policy. The
exported FP32 TorchScript module owns observation normalization, clipping,
actor inference, action clipping, and conversion to joint-position targets.
Gazebo/ROS must provide the raw values below in exactly this order.

## Raw observation `[batch, 48]`

All velocity and gravity vectors use the robot base frame. Slice endpoints are
half-open Python indices.

| Slice | Raw value | Unit | Embedded preprocessing |
|---|---|---|---|
| `0:3` | base linear velocity xyz | m/s | multiply by `2.0` |
| `3:6` | base angular velocity xyz | rad/s | multiply by `0.25` |
| `6:9` | gravity projected into the base frame xyz | unitless | multiply by `1.0` |
| `9:12` | commanded vx, vy, yaw rate | m/s, m/s, rad/s | multiply by `2.0, 2.0, 0.25` |
| `12:24` | absolute joint positions in the order below | rad | subtract the default position |
| `24:36` | joint velocities in the order below | rad/s | multiply by `0.05` |
| `36:48` | previous clipped policy action | normalized action | multiply by `1.0` |

After offset and scaling, every observation is clipped to `[-100, 100]`. The
previous-action state is mandatory: initialize it to twelve zeros on reset and
replace it with the policy's clipped action after each inference. Omitting this
history, reusing joint-controller targets in its place, or normalizing outside
the module changes the policy input and is invalid.

## Action and joint order

The module returns `[batch, 12]` normalized actions clipped to `[-100, 100]`.
`joint_targets(raw)` applies:

```text
target_rad = clipped_action * 0.5 + default_joint_position_rad
```

| Index | Joint | Default rad |
|---:|---|---:|
| 0 | `LF_HAA` | 0.0 |
| 1 | `LF_HFE` | 0.4 |
| 2 | `LF_KFE` | -0.8 |
| 3 | `LH_HAA` | 0.0 |
| 4 | `LH_HFE` | -0.4 |
| 5 | `LH_KFE` | 0.8 |
| 6 | `RF_HAA` | 0.0 |
| 7 | `RF_HFE` | 0.4 |
| 8 | `RF_KFE` | -0.8 |
| 9 | `RH_HAA` | 0.0 |
| 10 | `RH_HFE` | -0.4 |
| 11 | `RH_KFE` | 0.8 |

Do not assume URDF declaration or controller order matches this table. The ROS
adapter must map joint states into this order and map targets back by name.

## TorchScript API

The artifact can be loaded with PyTorch alone; Isaac Gym, `legged_gym`,
`rsl_rl`, and the training runner are not inference dependencies.

```python
import torch

policy = torch.jit.load("policy.pt", map_location="cpu").eval()
raw = torch.zeros((1, 48), dtype=torch.float32)
with torch.inference_mode():
    action = policy(raw)
    normalized = policy.normalize_observations(raw)
    joint_target_rad = policy.joint_targets(raw)
```

The control period is 20 ms (50 Hz). E08 benchmarks the policy forward pass at
batch size 1 after warmup; it does not include ROS transport, state estimation,
or the Gazebo controller. The policy artifact does not contain PD gains, torque
limits, a stale-input watchdog, or safe-stop logic. Those are requirements of
the next Gazebo/ROS integration stage.

## ROS boundary

- Navigation input: `/p01/cmd_vel_nav`, `geometry_msgs/Twist`.
- Limited command: `/p01/cmd_vel_limited`, with freshness and bounds checks.
- Safety: `/p01/locomotion/enable` and `/p01/safe_stop` remain independent of
  training code.
- Reset: clear the previous-action vector before the first inference.
- Invalid or stale state: do not call the policy with NaN/Inf or reuse stale
  data; enter the integration layer's safe-stop behavior.

The generated `manifest.json` is the machine-readable source of truth for the
same interface, hashes, source checkpoint, and acceptance thresholds.
