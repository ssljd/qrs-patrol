# ROS Noetic 源码工作区

这里仅保存 catkin 源码。统一构建入口 `make ros-build` 会把 build、devel、日志和缓存放入
工作区顶层 `tmp/qrs-catkin/`，不得在本目录生成中间产物。

## 包职责

| 包 | 职责 |
|---|---|
| `qrs_patrol_description` | ANYmal C URDF/Xacro、网格、关节名、transmission 和资产许可证 |
| `qrs_patrol_bringup` | 工业/功能场景、Gazebo 仿真、传感器和 RViz |
| `qrs_patrol_control` | 12 关节控制器、PPO 推理适配和腿式里程计 |
| `qrs_patrol_navigation` | GMapping、AMCL、move_base/DWA、路线和巡检任务 |
| `qrs_patrol_perception` | 图像异常算法的 ROS 消息适配 |
| `qrs_patrol_system` | 原始/受保护 I/O、健康监督、安全停车、恢复和系统组合 |

## 场景目录

```text
qrs_patrol_bringup/
├── launch/
├── rviz/
├── scenes/
│   ├── industrial/<scene_id>/
│   │   ├── world.world
│   │   ├── map.yaml
│   │   ├── map.pgm
│   │   └── patrol_route.yaml
│   └── functional/
└── worlds/experiments/
```

四个工业场景、功能场景及其完整启动命令统一维护在
`../../docs/SCENARIOS.md`，此处不复制命令表。

## 推荐入口

```bash
make ros-build
make system-dry-run HEADLESS=1
make system
```

单项功能显示使用 `make visualize SCENARIO=<名称>`；不要直接拼接底层 launch 参数，除非正在
开发 ROS 包。底层节点与话题契约见仓库 `interfaces/`，目录和重要文件职责见
`docs/ARCHITECTURE.md`。
