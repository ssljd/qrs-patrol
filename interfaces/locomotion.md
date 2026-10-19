# P01 locomotion contract

This is the frozen 48-to-12 locomotion interface. The selected production
deployment artifact is the DR2 seed-0 policy selected under
`runs/P01/e15_policy/20261015-r2/`; its manifest and SHA-256 are authoritative. The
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

The control period is 20 ms (50 Hz). The export benchmark measures the policy forward pass at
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

## ROS/Gazebo implementation

`qrs_patrol_control/locomotion_policy_node.py` is the only ROS adapter around
the frozen policy. At 50 Hz it reorders joint state, rotates IMU values into
`base`, estimates linear velocity from contacted feet, limits the navigation
command, assembles the 48 raw values, runs TorchScript, and bounds/slew-limits
the 12 targets.

The default low-level path sends targets to Gazebo's native 1 kHz
`effort_controllers/JointPositionController` instances. Python PD effort
control and the upstream ANYdrive LSTM are explicit comparison modes, not the
default claim. A command below the stand threshold requests the known default
stance because the frozen actor produces a non-zero action at zero command.

The policy node deliberately has no `/gazebo/model_states` subscription. Its
runtime inputs are `/p01/cmd_vel_nav`, joint state, IMU, four foot-contact
topics, TF, and previous action. Gazebo truth is consumed only by the
independent `locomotion_probe.py` evaluator.

Terrain trials additionally use `terrain_probe.py`. Only that
independent probe reads `/gazebo/model_states` and `/gazebo/link_states` to
measure body progress, audited terrain rise, and foot lift. Neither topic is a
policy input.

## Safety and observability

- velocity and acceleration limits precede policy inference;
- stale state, unavailable IMU TF, and invalid output latch a safe stop;
- joint target, target slew, torque, joint velocity, tilt, and estimated base
  height are bounded;
- disabled and safe-stop states request the default stance in every fresh-state
  controller mode; stale effort-state input produces zero torque;
- `/p01/locomotion/enable`, `/p01/locomotion/reset`, and `/p01/safe_stop`
  provide explicit lifecycle control;
- `/p01/locomotion/status` reports state, reason, input ages, controller mode,
  contacts, frequency, P95 latency, and clip/error counters.

The suspended calibration world has zero gravity and no ground. The flat-world
launch uses a deterministic paused-spawn-unpause sequence and explicit URDF
position limits. The upstream Isaac Gym asset omits these limits because its
loader supplies them separately; without the vendored bounds Gazebo converts
each actuator to a zero-travel joint.

## Verification and replacement boundary

`make locomotion-validate` runs independent CPU replay and clean suspended, stand,
forward, reverse, lateral, and yaw Gazebo instances. Intermediates go to the
workspace-level `tmp/`; formal JSON evidence goes to
`runs/P01/e15_policy_integration/<BATCH_ID>/evidence/`. The audit recomputes
each threshold instead of trusting a probe status.

To optimize locomotion, replace `policy.pt` together with its manifest and
update only the declared policy/interface configuration. Do not put navigation,
patrol, Gazebo truth, or evaluation logic inside the policy adapter. The locomotion audit
covers manual low-speed commands; the integrated chain additionally validates
terrain and the `move_base`-driven full patrol route.

`make terrain-validate` freezes three fresh-instance trials: a 5-degree
slope, a three-step world whose first required step is 1 cm, and a μ=0.7
floor. `make integrated-patrol-validate` then verifies the complete navigation-to-PPO
chain. Formal batches `20261016-r5` and `20261016-r6` pass all three layers.
Replacing the policy must preserve this contract and rerun M0, terrain, and
patrol audits.
