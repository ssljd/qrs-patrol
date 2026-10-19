# P01 unified system and safety contract

The four production worlds, eight fault cases and manual launch commands are
indexed in [`docs/SCENARIOS.md`](../docs/SCENARIOS.md).

The production runtime replaces stage-by-stage entry points with one composition root:
`configs/runtime/system.yaml`. The file selects the accepted robot, world, policy,
map, route, navigation, perception and safety components. It deliberately does
not copy algorithm parameters from those files.

## Configuration ownership

| Change | Owning file or module | Why |
|---|---|---|
| Select a different accepted component | `configs/runtime/system.yaml` and `release/production.yaml` | These select the composition and accepted artifacts. |
| Tune PPO command, observation or joint safety | `configs/runtime/locomotion.yaml` and `qrs_patrol_control` | Locomotion owns its algorithm contract. |
| Change patrol goals | `qrs_patrol_bringup/scenes/industrial/<scene>/patrol_route.yaml` | Each route stays with its world and map, independent of the launcher. |
| Tune AMCL | `qrs_patrol_navigation/config/amcl.yaml` | Localization parameters have one owner. |
| Tune move_base, DWA or costmaps | `qrs_patrol_navigation/config/` | Planning remains replaceable without safety-node edits. |
| Replace anomaly detection | `configs/runtime/perception.yaml` and `qrs_patrol_perception` | Event interfaces stay stable while the detector changes. |
| Change health thresholds or recovery policy | `configs/runtime/system.yaml` under `health` | Cross-component safety belongs to the system layer. |
| Change a formal fault protocol | `configs/runtime/system.yaml` under `faults` | Injection and audit read the same declaration. |

The system loader validates every referenced path and hashes the composition
file plus every component file. Formal evidence records this fingerprint, so a
silent component edit cannot be presented as the accepted configuration.

## Runtime data path

```text
Gazebo sensors ──> /p01/raw/* ──> fault I/O guard ──> /p01/io/*
                                                        │
                           ┌────────────────────────────┤
                           ▼                            ▼
                  AMCL / move_base              health supervisor
                           │                            │
                    /p01/raw/cmd_vel_nav                │ critical
                           │                            ▼
                           └─> guard ─> /p01/cmd_vel_nav ─> PPO ─> joints
                                                            ▲
                                                   safe-stop/recovery
```

Raw and guarded topics must never alias. Operational nodes consume guarded
topics, while the health supervisor compares both sides of the navigation
command boundary to detect delay. The health supervisor consumes IMU, joint
states, scan, camera, AMCL pose, TF, local plan, navigation command, policy
status/action, collision status and host resources. It does not subscribe to
`/gazebo/model_states`; Gazebo truth is limited to independent acceptance
probes and controlled fault actuation.

## State and recovery semantics

`NORMAL`, `WARNING` and `DEGRADED` may recover automatically after the declared
stable window. `SAFE_STOP` is latched: a lower-severity observation cannot
downgrade it, and cleared inputs alone cannot resume motion. The
`/p01/system/recover` service is accepted only after every issue is clear. It
resets locomotion history, re-enables the controller and permits at most two
attempts; a further failed attempt enters `ABORTED`.

The live JSON status is published on `/p01/system/health`; transitions and
safe-stop/recovery actions are published on `/p01/system/events` and appended
to the session event log. CPU, memory, NVIDIA GPU and disk metrics are included
in the health snapshot.

## Commands

Normal visual operation keeps injection disabled:

```bash
make system
```

The command opens Gazebo and RViz by default and stores all runtime output under
the workspace-level `tmp/system/`. For headless execution use
`make system HEADLESS=1`.

Fault injection is opt-in and intended only for a controlled simulation:

```bash
make system ALLOW_FAULT_INJECTION=1
# In another terminal:
make fault FAULT=sensor_interruption
```

Accepted fault names are `sensor_interruption`, `message_delay`, `data_freeze`,
`localization_jump`, `road_blockage`, `action_delay`, `external_push` and
`inference_stop`. An ordinary `make system` launch rejects all injection
requests.

Formal safety validation uses one fresh ROS master and Gazebo instance per fault:

```bash
make safety-validate BATCH_ID=<new-batch> \
  M0_BATCH_ID=20261016-r5 \
  TERRAIN_BATCH_ID=20261016-r5 \
  PATROL_BATCH_ID=20261016-r6
```

Formal evidence is written to `runs/P01/e16_fault_recovery/<BATCH_ID>/`.
Catkin builds, ROS/Gazebo logs, Python caches and other intermediate files are
written only beneath the workspace-level `tmp/e16-formal-<BATCH_ID>/`.
The current accepted safety batch is `20261018-r1`; the complete current release
status and configuration fingerprint are recorded in
[`docs/ACCEPTANCE.md`](../docs/ACCEPTANCE.md).

