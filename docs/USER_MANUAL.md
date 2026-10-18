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

三条命令均成功后，生产配置、策略、地图、路线和 ROS 启动链才具备启动条件。

## 2. 基本命令

| 命令 | 启动或检查的内容 | 是否打开窗口 |
|---|---|---|
| `make smoke` | 仓库入口与必需文件快速检查 | 否 |
| `make ros-build` | 在工作区顶层 `tmp/qrs-catkin/` 隔离编译全部 ROS 包 | 否 |
| `make system-dry-run HEADLESS=1` | 校验生产配置并打印最终 `roslaunch` 命令 | 否 |
| `make system` | 完整巡检系统：Gazebo、ANYmal C、PPO、导航、巡检、感知、安全监督、RViz | 是 |
| `make system SCENE=substation_room` | 指定工业场景并运行同一完整系统 | 是 |
| `make system HEADLESS=1` | 与完整系统相同，但关闭 Gazebo GUI 和 RViz | 否 |
| `make visualize-list` | 列出可单独运行的可视化场景 | 否 |
| `make visualize SCENARIO=locomotion` | 单独显示 PPO 四足运动 | 是 |
| `make visualize SCENARIO=integrated_patrol` | 显示导航到 PPO 的完整巡检链 | 是 |
| `make rl-visualize-list` | 列出六个 Isaac Gym 强化学习场景 | 否 |
| `make rl-visualize SCENARIO=stairs` | 在 Preview 4 中显示一个强化学习场景 | 是 |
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
make system SCENE=manufacturing_floor
make system SCENE=warehouse_park
make system SCENE=underground_passage
scripts/run_system.sh --no-mission
scripts/run_system.sh --no-perception
scripts/run_system.sh --route /绝对路径/自定义路线.yaml
```

`--no-mission` 保留机器人、导航、感知和安全监督，但不自动执行路线；`--no-perception`
不启动异常检测。自定义路线必须符合 `configs/runtime/patrol_route.yaml` 的结构。

## 4. 切换四个完整场景

所有工业、Gazebo、Isaac Gym和验收子场景的完整说明集中在
[`SCENARIOS.md`](SCENARIOS.md)，本节保留日常生产入口。

四个场景不是四套系统；下面四条命令只替换 world/map/route：

```bash
make system SCENE=substation_room
make system SCENE=manufacturing_floor
make system SCENE=warehouse_park
make system SCENE=underground_passage
```

启动前可以先做无窗口检查：

```bash
make system-dry-run SCENE=substation_room HEADLESS=1
```

场景名和资源路径集中在 `configs/runtime/scenes.yaml`。算法参数仍由运动、导航和感知的
原有生产配置拥有。

## 5. 单独显示机器人和场景

先查看场景：

```bash
make visualize-list
```

常用场景：

| 场景 | 命令 | 用途 |
|---|---|---|
| 模型 | `make visualize SCENARIO=model` | 检查模型、关节和控制器 |
| 传感器 | `make visualize SCENARIO=sensors` | 检查 LiDAR、RGB-D、点云和 TF |
| 建图 | `make visualize SCENARIO=mapping` | 运行 GMapping |
| 定位 | `make visualize SCENARIO=localization` | 使用已验收地图运行 AMCL |
| 基础巡检 | `make visualize SCENARIO=patrol` | 运行历史运动学任务回归 |
| 完整巡检 | `make visualize SCENARIO=integrated_patrol` | 运行 move_base/DWA → PPO 链 |
| 避障 | `make visualize SCENARIO=obstacle` | 显示冻结的障碍场景协议 |
| 异常检测 | `make visualize SCENARIO=anomaly` | 显示受控视觉异常代理 |
| 四足运动 | `make visualize SCENARIO=locomotion` | 循环站立、前后、侧移和转向 |
| 坡道/台阶/低摩擦 | `terrain_slope`、`terrain_stairs`、`terrain_low_friction` | 观察地形能力边界 |

只打印某场景的命令：

```bash
make visualize-dry-run SCENARIO=integrated_patrol
```

覆盖注册表中已声明的 launch 参数：

```bash
scripts/visualize.sh locomotion --set demo=false
scripts/visualize.sh terrain_slope --set spawn_x=-0.5
```

新增可视化通常只需在 `configs/visual_scenarios.yaml` 增加一项，无需修改 Python。

### 5.1 Isaac Gym训练/评测场景

强化学习Viewer与Gazebo入口分开，使用固定的Preview 4环境：

```bash
make rl-visualize-list
make rl-visualize-dry-run SCENARIO=flat_tracking
make rl-visualize SCENARIO=flat_tracking
make rl-visualize SCENARIO=slope
make rl-visualize SCENARIO=stairs
make rl-visualize SCENARIO=random_terrain
make rl-visualize SCENARIO=push
make rl-visualize SCENARIO=low_friction
```

默认Viewer加载当前生产策略对应的原始训练检查点。查看其他训练阶段时传入
`CHECKPOINT_FILE=/绝对路径/model_300.pt`；显示步数使用 `STEPS=<数量>`。训练制度和每个
场景的扰动含义见[场景手册](SCENARIOS.md#4-六个-isaac-gym-强化学习场景)。

## 6. 运行状态与故障注入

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

故障注入只用于受控仿真。终端 A：

```bash
make system ALLOW_FAULT_INJECTION=1
```

终端 B：

```bash
make fault FAULT=sensor_interruption
```

可用故障为 `sensor_interruption`、`message_delay`、`data_freeze`、
`localization_jump`、`road_blockage`、`action_delay`、`external_push` 和
`inference_stop`。普通 `make system` 会拒绝注入请求。

`SAFE_STOP` 是锁存状态；故障消失不会自动恢复。确认 `/p01/system/health` 中问题已清除后：

```bash
rosservice call /p01/system/recover
```

## 7. E17 四场景验收

生成 M0 的 40 回合计划：

```bash
make e17-plan TIER=M0 OUTPUT=../../tmp/e17-m0-plan.json
```

计划按 C0～C4 分配每场景 10 回合，并覆盖不少于 3 个种子。正式入口会隔离编译 ROS，
为每回合启动全新的 ROS master/Gazebo，施加冻结 profile 的真实扰动，随后执行 20 分钟
连续巡检、严格组装并独立审计：

```bash
BATCH_ID=<YYYYMMDD-rN> make e17-validate
```

调试单回合和连续探针只写顶层 `tmp/`：

```bash
scripts/experiments/p01_e17_validate_four_scenes.sh \
  --debug-episode warehouse_park sensor_interruption
scripts/experiments/p01_e17_validate_four_scenes.sh --debug-continuous 60
```

已有 campaign JSON 可用独立审计器重算结论：

```bash
make e17-audit \
  RESULTS=../../tmp/e17-campaign-results.json \
  OUTPUT=../../tmp/e17-audit.json
```

每条回合记录的 `profile` 必须属于该条件；`applied_perturbations` 和
`perturbation_evidence` 必须一一对应且证据标记为已观测。同一场景同一条件的两个
profile 合并后必须覆盖配置声明的全部要求。

单回合达到 360 秒墙钟上限时，探针从持久化的 patrol progress 生成一条
`episode_timed_out: true` 的失败记录并继续 campaign；它不会把超时改成成功，也不会因
一个允许计入统计的路线失败而丢弃后续回合。

审计覆盖运动/跌倒、路线/到达误差、碰撞/重规划、异常 Macro-F1、推理/实时率/资源、
故障检测/响应/恢复和 20 分钟连续运行。`--audit` 仅用于归档已有外部 campaign；正式默认
路径应使用上述 `make e17-validate`，以保留逐回合原始日志和计划对应关系。

正式入口要求仓库干净且拒绝覆盖已有 `runs/P01/e17_four_scene/<BATCH>/`。
如果正式运行因终端或编排进程中断，可在确认遗留 ROS/Gazebo 进程已退出后，从同一个
干净提交执行：

```bash
BATCH_ID=<原批次> scripts/experiments/p01_e17_validate_four_scenes.sh --resume
```

续跑会重新生成并比对冻结计划、比对三份生产配置，只跳过身份与状态文件均校验通过的
回合；未完成回合移入顶层 `tmp/e17-formal-<批次>/resume-quarantine/` 后重跑。续跑会先
对隔离 Catkin 工作区执行增量重建，日志为正式证据目录中的
`catkin-resume-build-<时间>-<PID>.log`，避免代码修复后继续使用旧安装脚本。续跑提交和时间
写入正式证据的 `resume-history.txt`。不得手工补写 `result.json` 或状态文件。

当前通过的 M0 正式批次为 `20261018-r1`：40 回合完整，运动/路线成功率 95%，跌倒率
2.5%，碰撞率 0，故障检测/恢复率 100%，连续运行 1,200.009 秒且未处理异常为 0。查看
最终结论与连续运行原始结果：

```bash
jq '.' runs/P01/e17_four_scene/20261018-r1/evidence/e17-audit.json
jq '.' runs/P01/e17_four_scene/20261018-r1/evidence/continuous/result.json
```

长时间正式运行应放在不会随终端关闭而退出的会话中，例如 `tmux`/`screen` 或用户级服务；
若运行器被中断，不得保留失去父进程管理的 ROS/Gazebo 实例继续计时，应先停止该实例，
再使用上述 `--resume`。中断前已通过严格状态校验的离散回合不会重跑。

## 8. 文件和输出位置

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

## 9. 常见问题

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
