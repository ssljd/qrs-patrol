# QRS visual-scenario contract

The visual launcher is a demonstration layer and does not alter the frozen
E09--E14 acceptance scripts. Its default registry is
`configs/visual_scenarios.yaml`; every scenario resolves to one ROS1 launch
file and a declared set of launch arguments.

## Built-in scenarios

- `model`: ANYmal C in the flat Gazebo world.
- `sensors`: Gazebo plus RViz sensor and calibration views.
- `mapping`: GMapping in the warehouse room.
- `localization`: AMCL with the newest formal E11 map.
- `patrol`: automatic E12 fixed-route patrol.
- `obstacle`: automatic E13 obstacle sequence.
- `anomaly`: E14 controlled visual proxies plus confirmed event publication.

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
  <include file="$(find qrs_patrol_navigation)/launch/e11_mapping.launch">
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
scripts/p01_visualize_scenarios.sh --registry /path/to/my-scenes.yaml my_feature
```

Registry values may use `${PROJECT_ROOT}`, `${WORKSPACE_ROOT}`,
`${WORKSPACE_TMP}`, `${SESSION_DIR}` and `${LATEST_E11_MAP}`. `--set
NAME=VALUE` may override a launch argument already declared by the selected
scenario. The launcher never evaluates registry content as a shell command.

This layer displays existing capabilities; it does not upgrade the E11--E14
M0 kinematic adapter to legged dynamics or PPO control.
