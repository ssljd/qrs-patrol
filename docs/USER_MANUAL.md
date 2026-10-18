# QRS Patrol 使用手册

本手册面向日常运行、演示和验收。所有命令均在 `qrs-patrol` 仓库根目录执行。
生产系统只读取 `configs/runtime/`、`release/production.yaml` 和无阶段编号的 ROS 文件；
`experiments/` 中的内容仅用于复现实验。

## 1. 环境要求

- Ubuntu 20.04、ROS Noetic、Gazebo 11。
- Python 3.8；Isaac Gym 训练使用 Preview 4。
- 工作区中存在 `legged_gym` 和 `rsl_rl`，且已准备 `robotics_rl` Conda 环境。
- 正式策略和地图证据保持在 `runs/P01/`。生产版本选择记录在 `release/production.yaml`。

先做不启动 GUI 的基础检查：

```bash
make smoke
make ros-build
make system-dry-run HEADLESS=1
make test
```

四条命令均成功后，生产配置、策略、地图、路线和 ROS 启动链才具备启动条件。

## 2. 基本命令

| 命令 | 启动或检查的内容 | 是否打开窗口 |
|---|---|---|
| `make smoke` | 仓库入口与必需文件快速检查 | 否 |
| `make ros-build` | 在工作区顶层 `tmp/qrs-catkin/` 隔离编译全部 ROS 包 | 否 |
| `make system-dry-run HEADLESS=1` | 校验生产配置并打印最终 `roslaunch` 命令 | 否 |
| `make system` | 完整巡检系统：Gazebo、ANYmal C、PPO、导航、巡检、感知、安全监督、RViz | 是 |
| `make system HEADLESS=1` | 与完整系统相同，但关闭 Gazebo GUI 和 RViz | 否 |
| `make test` | Python 回归测试和生产目录约束 | 否 |

日常演示优先使用 `make system`。它是唯一完整生产入口；`make visualize` 用于观察某个
子系统，不代表整个系统都已启动。

## 3. 一键启动完整系统

```bash
cd /home/sljd/Desktop/code/robotics_workspace/qrs/qrs-patrol
make system
```

启动后应看到：

1. Gazebo 加载仓库场景和 ANYmal C。
2. 四足策略节点向 12 个关节控制器发送有界目标。
3. AMCL、move_base/DWA 和四检查点巡检任务运行。
4. RViz 显示地图、机器人、激光、局部/全局规划和轨迹。
5. 感知节点发布异常事件，系统节点发布健康状态。

按当前终端的 `Ctrl-C` 停止。启动器先发送 `SIGINT`，给 ROS/Gazebo 最多 15 秒正常退出，
超时后再结束进程。不要直接关闭终端或强制杀死 `roscore`，否则可能留下 Gazebo 进程。

常用变体：

```bash
make system HEADLESS=1
scripts/run_system.sh --no-mission
scripts/run_system.sh --no-perception
scripts/run_system.sh --route /绝对路径/自定义路线.yaml
```

`--no-mission` 保留机器人、导航、感知和安全监督，但不自动执行路线；`--no-perception`
不启动异常检测。自定义路线必须符合当前工业场景目录内 `patrol_route.yaml` 的结构；各目录
位置见[场景与启动命令](SCENARIOS.md)。

## 4. 场景选择与可视化

四个工业场景、十二个 Gazebo/RViz 功能场景和六个 Isaac Gym Preview 4 场景的完整启动
命令、参数含义和观察重点统一维护在[场景与启动命令](SCENARIOS.md)。本手册不再复制场景
表格；日常运行时先按场景文档选择命令，再回到本手册查看启动、停止、状态和故障处理流程。

## 5. 运行状态与故障处理

主要 ROS 接口：

| 接口 | 含义 |
|---|---|
| `/p01/system/health` | 当前状态、问题、资源占用和恢复次数 |
| `/p01/system/events` | 状态切换、安全停车和恢复事件 |
| `/p01/system/recover` | 问题清除后的显式恢复服务 |
| `/p01/fault/inject` | 仅在显式启用时接受故障命令 |

查看状态：

```bash
rostopic echo /p01/system/health
rostopic echo /p01/system/events
```

故障注入只用于受控仿真。允许注入、另开终端执行故障以及全部故障 ID 的命令统一列在
[场景与启动命令](SCENARIOS.md#64-系统故障)。普通 `make system` 会拒绝注入请求。

`SAFE_STOP` 是锁存状态；故障消失不会自动恢复。确认 `/p01/system/health` 中问题已清除后：

```bash
rosservice call /p01/system/recover
```

## 6. 正式验收

正式批次、E17 运行/续跑命令、证据结构、验收门槛和当前结论只在
[验收与发布说明](ACCEPTANCE.md)中维护。本手册不复制正式实验协议，避免日常操作说明与
冻结验收要求发生版本分叉。

## 7. 文件和输出位置

- `configs/runtime/`：生产参数，允许调优。
- `release/production.yaml`：生产版本所选策略及正式证据来源。
- `ros_ws/src/`：ROS 节点、launch、机器人模型、世界和 RViz。
- `src/qrs_patrol/locomotion/`：四足运动、策略接口和运动验收。
- `src/qrs_patrol/navigation/`：定位、避障和巡检任务逻辑。
- `src/qrs_patrol/perception/`：计算机视觉异常检测；不要与显示功能混淆。
- `src/qrs_patrol/training/`：Isaac Gym/PPO 训练、评测、导出和实验报告。
- `src/qrs_patrol/system/`、`benchmarking/`：生产组合、安全监督和四场景审计。
- `src/qrs_patrol/visualization/`：Gazebo/RViz 启动编排。
- `experiments/`、`configs/experiments/`、`scripts/experiments/`：历史实验复现。
- `runs/`：不可随意改写的正式实验与验收证据。
- 工作区顶层 `tmp/`：日志、缓存、catkin build/devel、运行会话等中间产物。

完整系统每次运行创建 `tmp/system/p01-*` 会话目录；可视化创建
`tmp/visual-demo/<场景>-*`。生产任务不得把缓存或临时日志写入源码目录。

## 8. 常见问题

`roslaunch is unavailable`：确认安装 ROS Noetic。生产脚本会自动加载
`/opt/ros/noetic/setup.bash`，该文件不存在时不会继续。

策略或 actuator 文件缺失：运行 `make system-dry-run HEADLESS=1` 查看缺失路径，再核对
`release/production.yaml` 和工作区中的 `legged_gym`。

Gazebo 有模型但不运动：检查 `/p01/locomotion/status`、关节状态、IMU 与接触话题；确认
没有进入 `SAFE_STOP`，并确认不是使用 `demo=false` 的单独运动场景。

机器人像平移而不是抬脚：`patrol` 是历史运动学回归；观察真实 PPO 关节运动应使用
`locomotion`、`integrated_patrol` 或完整的 `make system`。

GUI 启动失败：先运行 `make system HEADLESS=1` 区分算法/ROS 问题与显示驱动问题；远程
会话还需正确配置 `DISPLAY` 和图形转发。

配置修改后启动失败：先运行 `make test` 和 `make system-dry-run HEADLESS=1`。字段说明见
[配置手册](CONFIGURATION.md)，算法替换流程见[开发指南](DEVELOPMENT.md)。
