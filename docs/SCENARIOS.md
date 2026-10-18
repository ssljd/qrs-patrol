# QRS Patrol 场景与可视化手册

本文是项目场景的权威索引。QRS Patrol 中的“场景”分为四类，不能混为一谈：

1. **工业生产场景**：同一完整系统切换不同 Gazebo 工业世界。
2. **Gazebo/RViz 功能场景**：单独观察模型、传感器、导航、感知或腿式控制。
3. **Isaac Gym 强化学习场景**：使用同一策略分别观察六种训练评测环境。
4. **验收子场景/条件**：障碍、视觉状态、故障和系统压力协议，不是另一套生产系统。

所有命令均从仓库根目录执行。ROS/Gazebo 使用系统 Python；Isaac Gym 使用 Preview 4 的
`robotics_rl` Python 3.8 环境。缓存、Viewer 缓存和临时日志统一写入工作区顶层 `tmp/`。

## 1. 快速入口

```bash
make visualize-list       # 12 个 Gazebo/RViz 功能场景
make rl-visualize-list    # 6 个 Isaac Gym 强化学习场景
make system-dry-run HEADLESS=1
```

推荐按以下顺序人工查看：模型 → 传感器 → PPO 平地运动 → 三个 Gazebo 地形 → 六个 Isaac
Gym 场景 → 定位/建图 → 避障/异常 → 完整巡检 → 四个工业场景。

## 2. 四个工业生产场景

四个工业场景都从 `configs/runtime/system.yaml` 启动同一套 ANYmal C、PPO、AMCL、
move_base/DWA、感知和安全监督，只替换 `world/map/route`。

| ID | 场景说明 | 可视化命令 |
|---|---|---|
| `substation_room` | 封闭配电房、设备柜和狭窄巡检通道 | `make system SCENE=substation_room` |
| `manufacturing_floor` | 机床、工位和开放交叉通道 | `make system SCENE=manufacturing_floor` |
| `warehouse_park` | 货架、立柱和仓内环形巡检路线；默认场景 | `make system SCENE=warehouse_park` |
| `underground_passage` | 低照度、长走廊和通风设施 | `make system SCENE=underground_passage` |

只检查启动展开而不打开窗口：

```bash
make system-dry-run SCENE=substation_room HEADLESS=1
```

当前四个 world 已独立，但仍共用 `warehouse_map.yaml` 和 `patrol_route.yaml`。若之后改变某个
场景的可通行结构，应为它制作独立 map/route，再重跑定位、巡检和四场景验收。

## 3. 十二个 Gazebo/RViz 功能场景

| ID | 说明 | 启动命令 |
|---|---|---|
| `model` | ANYmal C 模型、12关节和控制器 | `make visualize SCENARIO=model` |
| `sensors` | LiDAR、RGB-D、点云、TF和方向标定物 | `make visualize SCENARIO=sensors` |
| `mapping` | 仓库环境中的 GMapping、激光和实时地图 | `make visualize SCENARIO=mapping` |
| `localization` | 使用生产地图运行 AMCL 并显示 TF | `make visualize SCENARIO=localization` |
| `patrol` | 历史运动学四点巡检回归；不是 PPO 抬脚步态 | `make visualize SCENARIO=patrol` |
| `integrated_patrol` | 腿式里程计、AMCL、move_base/DWA 到 PPO 的完整巡检链 | `make visualize SCENARIO=integrated_patrol` |
| `obstacle` | 顺序显示无障碍、静态障碍、窄道、横穿和完全封堵 | `make visualize SCENARIO=obstacle` |
| `anomaly` | 循环显示 normal 和四类受控视觉异常 | `make visualize SCENARIO=anomaly` |
| `locomotion` | 冻结 PPO 循环执行站立、前后、侧移和转向 | `make visualize SCENARIO=locomotion` |
| `terrain_slope` | Gazebo 5° 坡道 | `make visualize SCENARIO=terrain_slope` |
| `terrain_stairs` | Gazebo 三阶低台阶；正式结论只覆盖首个 1 cm 台阶 | `make visualize SCENARIO=terrain_stairs` |
| `terrain_low_friction` | Gazebo 摩擦系数 μ=0.7 地面 | `make visualize SCENARIO=terrain_low_friction` |

任一场景都可以先执行 dry-run：

```bash
make visualize-dry-run SCENARIO=integrated_patrol
```

`patrol` 使用历史运动学适配，可能表现为平移；观察真实关节抬脚必须使用 `locomotion`、
`integrated_patrol` 或 `make system`。

## 4. 六个 Isaac Gym 强化学习场景

六个场景共享 `anymal_c_flat` 的48维观测、12维动作和同一个检查点，仅改变地形、摩擦或
外部扰动。正式评测为20个并行环境、20秒、种子42；人工Viewer使用1个环境并默认运行
600步，不会训练或覆盖检查点。

| ID | 环境说明 | Viewer命令 |
|---|---|---|
| `flat_tracking` | 平整高摩擦地面，无外扰；观察基础步态和速度跟踪 | `make rl-visualize SCENARIO=flat_tracking` |
| `slope` | Isaac Gym三角网格坡地；观察上下坡和姿态稳定 | `make rl-visualize SCENARIO=slope` |
| `stairs` | 上、下台阶混合地形；观察抬脚和落脚 | `make rl-visualize SCENARIO=stairs` |
| `random_terrain` | 坡地、粗糙坡、台阶和离散地形混合 | `make rl-visualize SCENARIO=random_terrain` |
| `push` | 平地运行时周期性施加横向外扰 | `make rl-visualize SCENARIO=push` |
| `low_friction` | 低摩擦压力环境；观察打滑和恢复 | `make rl-visualize SCENARIO=low_friction` |

逐一查看可以直接执行：

```bash
make rl-visualize SCENARIO=flat_tracking
make rl-visualize SCENARIO=slope
make rl-visualize SCENARIO=stairs
make rl-visualize SCENARIO=random_terrain
make rl-visualize SCENARIO=push
make rl-visualize SCENARIO=low_friction
```

默认从生产策略 manifest 追溯并校验原始 `model_300.pt`。可调整显示步数、Python环境或指定
另一个训练检查点：

```bash
make rl-visualize SCENARIO=random_terrain STEPS=1200
make rl-visualize SCENARIO=stairs \
  CHECKPOINT_FILE=/绝对路径/model_300.pt
make rl-visualize SCENARIO=push \
  RL_PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python
```

不打开Isaac Gym窗口，仅确认场景参数和检查点：

```bash
make rl-visualize-dry-run SCENARIO=random_terrain
```

## 5. 强化学习训练制度

训练制度描述“策略如何训练”，六个Viewer场景描述“策略在哪里观察和评测”。二者是正交的：
任何阶段的检查点都可以通过 `CHECKPOINT_FILE` 放入任一Viewer场景比较。

| 制度 | 内容 | 训练入口 |
|---|---|---|
| `ppo_base` | `anymal_c_flat` 平地基础PPO，2048环境、300轮 | `make baseline LOG_ROOT=<空目录> SEED=0` |
| `dr0` | 名义条件，不启用随机化 | `make robust LOG_ROOT=<空目录> PHASE=dr0 SEED=0` |
| `dr1` | 摩擦、机体质量和质心随机化 | `make robust LOG_ROOT=<空目录> PHASE=dr1 SEED=0` |
| `dr2` | 在dr1上增加混合地形课程和周期推扰；当前生产策略来源 | `make robust LOG_ROOT=<空目录> PHASE=dr2 SEED=0` |
| `dr3` | 在dr2上增加观测噪声、动作延迟和电机强度随机化 | `make robust LOG_ROOT=<空目录> PHASE=dr3 SEED=0` |

训练默认无窗口。训练结束后用其检查点查看，例如：

```bash
make rl-visualize SCENARIO=random_terrain \
  CHECKPOINT_FILE=runs/P01/e07_robustness/dr2/<批次>/evidence/training/<运行>/model_300.pt
```

## 6. 验收子场景与条件

这些项目用于自动回归或故障验收，通常会在一个GUI中顺序播放，或者在完整系统中逐个注入。

### 6.1 运动动作

`suspended`、`stand`、`forward`、`reverse`、`lateral`、`yaw`。人工观察使用
`make visualize SCENARIO=locomotion`；单项自动诊断使用：

```bash
scripts/experiments/p01_e15_validate_policy_integration.sh --debug-scenario reverse
```

### 6.2 障碍协议

`no_obstacle_baseline`、`single_static_obstacle`、`narrow_passage`、
`slow_crossing_obstacle`、`complete_blockage`。下面的可视化入口会按顺序运行并显示五项：

```bash
make visualize SCENARIO=obstacle
```

### 6.3 感知状态

`normal`、`foreign_object`、`status_change`、`gauge_out_of_range`、
`smoke_fire_proxy`。它们是受控彩色代理，不代表真实工业危险识别能力：

```bash
make visualize SCENARIO=anomaly
```

### 6.4 八类系统故障

`sensor_interruption`、`message_delay`、`data_freeze`、`localization_jump`、
`road_blockage`、`action_delay`、`external_push`、`inference_stop`。

```bash
make system ALLOW_FAULT_INJECTION=1
# 另开终端，每次注入一项
make fault FAULT=sensor_interruption
```

单故障自动诊断：

```bash
scripts/experiments/p01_e16_validate_fault_recovery.sh \
  --debug-fault external_push
```

### 6.5 四场景系统压力条件

| 条件 | 内容 |
|---|---|
| `C0` | 正常条件 |
| `C1` | 地形、摩擦和外力扰动 |
| `C2` | 静态障碍、动态障碍和完全封堵 |
| `C3` | 传感器噪声、延迟和中断 |
| `C4` | CPU/GPU负载和推理延迟 |

查看40回合M0计划及运行单个调试回合：

```bash
make e17-plan TIER=M0
scripts/experiments/p01_e17_validate_four_scenes.sh \
  --debug-episode warehouse_park sensor_interruption
```

人工可视化只能观察现象，不能替代正式的20回合强化学习评测、地形审计、故障恢复审计或
四场景40回合验收。
