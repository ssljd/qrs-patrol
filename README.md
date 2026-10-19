# qrs-patrol

QRS Patrol 是面向工业巡检的统一四足机器人项目。系统以 ANYmal C 为仿真模型，组合
Isaac Gym Preview 4 强化学习、ROS Noetic、Gazebo、SLAM/定位、move_base/DWA、视觉异常
检测、巡检任务和故障恢复。生产代码按功能组织，不按历史开发批次复制目录或入口。

## 快速开始

从仓库根目录运行基础检查：

```bash
make smoke
make ros-build
make system-dry-run HEADLESS=1
make test
```

打开默认工业场景的完整系统：

```bash
make system
```

选择其他工业场景时使用参数化入口，场景 ID 和逐场景命令见场景手册：

```bash
make system SCENE=<场景ID>
```

列出可视化场景和强化学习算法：

```bash
make visualize-list
make rl-visualize-list
make rl-algorithms
```

## 强化学习入口

当前实现 `ppo`、`ppo_lstm`、`a2c` 和 `sac`。所有算法共享统一的训练入口、外层预算参数、
`training-result.json` 检查点索引和 Viewer 入口：

```bash
make rl-train ALGORITHM=ppo \
  TASK=anymal_c_flat LOG_ROOT=../../tmp/rl/smoke/ppo-seed0 \
  NUM_ENVS=64 ITERATIONS=5 SEED=0

make rl-validate ALGORITHM=ppo \
  LOG_ROOT=../../tmp/rl/smoke/ppo-seed0 \
  SCENARIO=flat_tracking STEPS=1200
```

完整的 PPO、PPO-LSTM、A2C、SAC 训练和图形验证命令见
[使用手册](docs/USER_MANUAL.md)。

## 当前能力边界

- 四个几何、地图和巡检路线互不相同的工业场景可由同一系统入口切换。
- Gazebo/RViz 提供模型、传感器、建图、定位、巡检、避障、感知、运动和地形显示。
- Isaac Gym 提供平地、坡地、台阶、随机地形、外力推扰和低摩擦 Viewer。
- PPO 已进入无状态 48 维观测到 12 维动作的生产发布链。
- PPO-LSTM 和 SAC 已具备训练、检查点加载、评测和 Viewer 链路，但尚未进入生产导出链。
- 已保存的正式批次可以追溯，但工业场景重建后仍需在干净提交上重新做完整正式验收；
  准确结论见[验收与发布说明](docs/ACCEPTANCE.md)。

## 文档顺序

| 文档 | 何时阅读 |
|---|---|
| [使用手册](docs/USER_MANUAL.md) | 启动系统、训练算法、加载检查点和排障 |
| [场景与启动命令](docs/SCENARIOS.md) | 查找所有工业、Gazebo/RViz 和 Isaac Gym 场景命令 |
| [架构说明](docs/ARCHITECTURE.md) | 理解目录、重要文件、数据流和模块边界 |
| [配置手册](docs/CONFIGURATION.md) | 修改系统、算法、运动、地图或路线参数 |
| [开发指南](docs/DEVELOPMENT.md) | 添加算法、节点、场景或可视化功能 |
| [实验说明](docs/EXPERIMENTS.md) | 运行批量研究、回归和正式协议 |
| [验收说明](docs/ACCEPTANCE.md) | 查看门槛、证据和当前发布结论 |

各文档只维护一种信息：日常命令不复制到架构文档，场景命令不复制到配置文档，历史结果不
堆放在根 README。

## 顶层目录

```text
configs/       生产、算法、场景和实验配置
docs/          使用、场景、架构、配置、开发、实验和验收文档
interfaces/    运动、导航、任务、感知和安全的数据契约
release/       当前生产策略与产物选择
ros_ws/src/    ROS 包、机器人模型、工业场景、地图、launch 和 RViz
runs/          不可随意改写的正式证据
scripts/       系统、显示、构建和批量实验入口
src/           可测试的 Python 算法与业务逻辑
tests/         单元、协议、目录和启动链测试
```

工作区顶层 `tmp/` 是唯一中间产物位置。源码仓库内不保存 catkin build/devel、Python 缓存、
临时日志或开发训练输出。
