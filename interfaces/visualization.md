# QRS visual-scenario contract

The visual launcher is a demonstration layer and does not alter the frozen
E09--E16 acceptance scripts. Its default registry is
`configs/visual_scenarios.yaml`; every scenario resolves to one ROS1 launch
file and a declared set of launch arguments.

The authoritative cross-backend catalog is `docs/SCENARIOS.md`. This contract
covers ROS/Gazebo entries only. Isaac Gym scenes use
`qrs_patrol.training.visualize` and `make rl-visualize SCENARIO=<id>` so that
the interactive viewer and the formal evaluator share exactly the same scene
configuration.

## Built-in scenarios

- `model`: ANYmal C in the flat Gazebo world.
- `sensors`: Gazebo plus RViz sensor and calibration views.
- `mapping`: GMapping in the warehouse room.
- `localization`: AMCL with the newest formal E11 map.
- `patrol`: automatic E12 fixed-route patrol.
- `obstacle`: automatic E13 obstacle sequence.
- `anomaly`: E14 controlled visual proxies plus confirmed event publication.
- `locomotion`: E15 frozen PPO with a repeating low-speed command sequence.
- `terrain_slope`: the same PPO in the accepted 5-degree slope world.
- `terrain_stairs`: the three-step world; only the first 1 cm step is accepted.
- `terrain_low_friction`: accepted μ=0.7 locomotion scene.
- `integrated_patrol`: accepted E15 move_base/DWA → PPO patrol regression.

GUI-capable scenarios default to `gui:=true`; scenarios with an RViz profile
also default to `rviz:=true`. Runtime logs, generated mission files and
obstacle results are written beneath the workspace-level
`tmp/visual-demo/<scenario>-<session>/` directory.

## Adding a feature or scene

Create a ROS launch file which includes an existing QRS launch and adds the
new node. For example:

```xml
<launch>
  <arg name="gui" default="true"/>
  <arg name="rviz" default="true"/>
  <include file="$(find qrs_patrol_navigation)/launch/mapping.launch">
    <arg name="gui" value="$(arg gui)"/>
    <arg name="rviz" value="$(arg rviz)"/>
  </include>
  <node name="my_feature" pkg="my_qrs_package" type="my_feature.py"
        output="screen"/>
</launch>
```

Then copy the registry schema into a custom YAML file and register the launch:

```yaml
schema_version: 1
scenarios:
  my_feature:
    title: My feature
    description: Mapping plus my new feature.
    package: my_qrs_package
    launch: my_feature_demo.launch
    arguments:
      gui: true
      rviz: true
    required_paths: []
```

Launch it without modifying Python:

```bash
scripts/visualize.sh --registry /path/to/my-scenes.yaml my_feature
```

Registry values may use `${PROJECT_ROOT}`, `${WORKSPACE_ROOT}`,
`${WORKSPACE_TMP}`, `${SESSION_DIR}`, `${PRODUCTION_MAP}` and `${POLICY_ARTIFACT_ROOT}`. `--set
NAME=VALUE` may override a launch argument already declared by the selected
scenario. The launcher never evaluates registry content as a shell command.

The `locomotion` scenario is the E15 manual-command dynamic path. Set `demo=false` to stop its
automatic sequence and publish a custom `/p01/cmd_vel_nav` command or attach a
new navigation node. `integrated_patrol` preserves the E15 accepted chain.
The production program is `make system`; it additionally starts guarded I/O,
health supervision, safe-stop/recovery and anomaly detection from the single
`configs/runtime/system.yaml` composition root. Earlier `patrol` and `obstacle`
scenarios remain available as E12/E13 kinematic regressions.

The terrain scenes are visual demonstrations, not substitutes for
`make e15-terrain-validate`. All three terrain scenarios pass the final
`20261016-r5` formal audit.
