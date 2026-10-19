# QRS Patrol 场景与启动命令

本文是项目中**唯一完整记录场景启动命令**的文档。其他文档分别负责环境安装、系统架构、
参数修改、算法开发或正式验收，不再重复维护逐场景命令表。

项目中的场景分为三类：

1. 工业生产场景：用完整生产系统运行四个 Gazebo 工业世界。
2. Gazebo/RViz 功能场景：单独显示模型、传感器、导航、感知或腿式控制功能。
3. Isaac Gym 场景：在 Preview 4 Viewer 中观察冻结策略的训练/评测环境。

验收条件和故障是同一场景中的测试条件，不是新的启动系统。所有命令均在仓库根目录执行：

```bash
cd /home/sljd/Desktop/code/robotics_workspace/qrs/qrs-patrol
```

运行产生的日志、缓存和会话目录统一写入工作区顶层 `tmp/`。正式验收证据才写入 `runs/`。

## 1. 命令类型和参数含义

| 命令形式 | 作用 | 是否打开窗口 |
|---|---|---|
| `make system` | 启动默认工业场景和完整巡检系统 | 是 |
| `make system SCENE=<工业场景ID>` | 切换工业 world/map/route，其他生产组件不变 | 是 |
| `make system-dry-run SCENE=<工业场景ID> HEADLESS=1` | 校验资源并打印最终 ROS 命令，不启动仿真 | 否 |
| `make system SCENE=<工业场景ID> HEADLESS=1` | 运行完整系统，但关闭 Gazebo GUI 和 RViz | 否 |
| `make visualize-list` | 列出 Gazebo/RViz 功能场景 | 否 |
| `make visualize SCENARIO=<功能场景ID>` | 启动一个 Gazebo/RViz 功能演示 | 是 |
| `make visualize-dry-run SCENARIO=<功能场景ID>` | 展开功能场景命令，但不启动 ROS/Gazebo | 否 |
| `make rl-visualize-list` | 列出 Isaac Gym 场景 | 否 |
| `make rl-visualize SCENARIO=<强化学习场景ID>` | 启动 Preview 4 Viewer 并加载策略检查点 | 是 |
| `make rl-visualize-dry-run SCENARIO=<强化学习场景ID>` | 校验 Viewer 参数和检查点，不创建窗口 | 否 |

`SCENE` 只用于完整工业系统；`SCENARIO` 用于功能演示或 Isaac Gym Viewer，二者不能互换。
`HEADLESS=1` 表示完整运行但不显示窗口；`dry-run` 表示只检查和打印命令，二者也不能混淆。

## 2. 四个工业生产场景

四个场景均启动 ANYmal C、冻结 PPO、腿式里程计、AMCL、move_base/DWA、四点巡检、异常
检测、I/O guard、健康监督、Gazebo 和 RViz。场景切换只更换
[`scenes.yaml`](../configs/runtime/scenes.yaml) 注册的 `world/map/route`。

| 场景与启动命令 | 场景内容 | 启动后重点观察 |
|---|---|---|
| `make system SCENE=substation_room` | `substation_room`：14×10 m 站房，MV/LV 开关柜分列，另有干式变压器、电容柜、计量柜和电缆沟 | 设备密集区定位、操作通道规划和四类电气检查点 |
| `make system SCENE=manufacturing_floor` | `manufacturing_floor`：18×14 m 车间，防护机器人单元、压力机、CNC、输送线和原料托盘分区布置 | 十字安全通道、制造单元绕行和工位巡检 |
| `make system SCENE=warehouse_park` | `warehouse_park`：20×16 m 仓库，六组长货架、装卸托盘、充电站与纵横叉车通道；默认场景 | 长货架遮挡、跨通道规划和四点环线任务 |
| `make system SCENE=underground_passage` | `underground_passage`：24×5 m 低照度服务隧道，带排水沟、通风管、泵柜和消防柜 | 走廊退化定位、远距离往返和壁侧障碍避让 |

不写 `SCENE` 时等价于启动默认的 `warehouse_park`：

```bash
make system
```

建议首次显示前逐个执行无窗口展开，确认 world、地图、路线、策略和 actuator 文件都存在：

```bash
make system-dry-run SCENE=substation_room HEADLESS=1
make system-dry-run SCENE=manufacturing_floor HEADLESS=1
make system-dry-run SCENE=warehouse_park HEADLESS=1
make system-dry-run SCENE=underground_passage HEADLESS=1
```

需要在服务器上运行完整节点但不显示图形时，例如：

```bash
make system SCENE=warehouse_park HEADLESS=1
```

场景资源位于：

| 资源 | 权威位置 | 作用 |
|---|---|---|
| 场景注册 | `configs/runtime/scenes.yaml` | 将场景 ID 映射到 world、map、route |
| 工业场景包 | `ros_ws/src/qrs_patrol_bringup/scenes/industrial/<场景ID>/` | 同一场景的 world、地图和路线 |
| 功能 world | `ros_ws/src/qrs_patrol_bringup/scenes/functional/` | 平地、传感器标定等可复用功能演示 |
| 实验 world | `ros_ws/src/qrs_patrol_bringup/worlds/experiments/` | 坡地、台阶、低摩擦等冻结验收条件 |
| 系统组合 | `configs/runtime/system.yaml` | 统一机器人、算法、话题和安全监督 |

每个工业目录都是自包含场景包，四个文件必须成套维护：

| 场景 ID | 场景目录 | 目录内文件 |
|---|---|---|
| `substation_room` | `scenes/industrial/substation_room/` | `world.world`、`map.yaml`、`map.pgm`、`patrol_route.yaml` |
| `manufacturing_floor` | `scenes/industrial/manufacturing_floor/` | `world.world`、`map.yaml`、`map.pgm`、`patrol_route.yaml` |
| `warehouse_park` | `scenes/industrial/warehouse_park/` | `world.world`、`map.yaml`、`map.pgm`、`patrol_route.yaml` |
| `underground_passage` | `scenes/industrial/underground_passage/` | `world.world`、`map.yaml`、`map.pgm`、`patrol_route.yaml` |

`world.world` 定义 Gazebo 几何、碰撞、材质和照明；`map.yaml` 与同目录 `map.pgm` 组成
map_server 地图；`patrol_route.yaml` 定义该场景检查点和到达/失败规则。四套 world 的空间尺寸、
碰撞布局和语义设备互不相同，四张地图的像素尺寸和障碍栅格也互不相同；路线检查点落在各自
场景的可通行区域。修改墙体、设备或障碍物后，只同步更新该场景目录及 `scenes.yaml`，再重跑
定位、避障、巡检和四场景验收。现有启动命令不受资源重建影响。

布局是面向算法验证的简化仿真，不冒充具体工厂的数字孪生。变电站采用 Schneider Electrical
Installation Guide 所示的 MV 开关柜、变压器、LV 开关柜和电容设备分区；制造单元参考 OSHA
对固定防护、围栏和物料输送的建议；仓储场景依据 OSHA 对机械搬运间距、畅通且标记通道的
要求；地下通道参考 FHWA 对照明、通风、排水及应急步道的设计要素。参考资料：
[室内变电站布置](https://www.electrical-installation.org/enwiki/Indoor_substation)、
[制造单元防护](https://obis.osha.gov/Publications/Mach_SafeGuard/chapt7.html)、
[仓储通道要求](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.176)、
[FHWA 隧道技术手册](https://www.fhwa.dot.gov/bridge/tunnel/pubs/nhi09010/tunnel_manual.pdf)。

## 3. 十二个 Gazebo/RViz 功能场景

这些命令用于观察单项功能，不代表完整生产系统已经启动。

| 完整命令 | 启动内容与用途 | 重要说明 |
|---|---|---|
| `make visualize SCENARIO=model` | `model`：平地加载 ANYmal C、12 个关节和控制器 | 用于先确认模型、姿态和控制器是否正常 |
| `make visualize SCENARIO=sensors` | `sensors`：显示 LiDAR、RGB-D、点云、TF 和方向标定物 | 用于核对传感器方向、频率和 RViz 显示 |
| `make visualize SCENARIO=mapping` | `mapping`：启动 GMapping、激光和实时地图 | 用于查看 SLAM 建图过程，不加载生产 AMCL |
| `make visualize SCENARIO=localization` | `localization`：加载生产地图并启动 AMCL | 用于检查 `map → odom → base_footprint` |
| `make visualize SCENARIO=patrol` | `patrol`：运行历史运动学四点巡检 | 机器人可能平移；这是任务状态机回归，不是 PPO 步态 |
| `make visualize SCENARIO=integrated_patrol` | `integrated_patrol`：运行 AMCL、move_base/DWA 到 PPO 的完整运动链 | 用于观察导航命令如何驱动真实关节动作 |
| `make visualize SCENARIO=obstacle` | `obstacle`：顺序执行五种冻结障碍条件 | 用于观察重规划、最小间距和完全封堵行为 |
| `make visualize SCENARIO=anomaly` | `anomaly`：循环显示正常与四类受控视觉状态 | 彩色代理只验证接口，不等于真实工业识别精度 |
| `make visualize SCENARIO=locomotion` | `locomotion`：循环执行站立、前后、侧移和转向 | 最直接观察四足抬脚、落脚和关节运动 |
| `make visualize SCENARIO=terrain_slope` | `terrain_slope`：在 Gazebo 5° 坡道运行冻结 PPO | 观察上下坡姿态和足端接触 |
| `make visualize SCENARIO=terrain_stairs` | `terrain_stairs`：显示三阶低台阶 | 正式结果只覆盖首个 1 cm 台阶，不应扩大结论 |
| `make visualize SCENARIO=terrain_low_friction` | `terrain_low_friction`：在摩擦系数 μ=0.7 地面运行 PPO | 观察打滑、恢复和速度跟踪 |

查看注册表而不启动：

```bash
make visualize-list
```

启动前检查任意功能场景，例如：

```bash
make visualize-dry-run SCENARIO=integrated_patrol
```

需要接入自己的速度发布器时，可以关闭 `locomotion` 的自动动作序列：

```bash
scripts/visualize.sh locomotion --set demo=false
```

此时用户可以向 `/p01/cmd_vel_nav` 发布允许范围内的命令。覆盖参数必须是
`configs/visual_scenarios.yaml` 中已经声明的 launch 参数。

## 4. 六个 Isaac Gym Preview 4 场景

六个场景共享 `anymal_c_flat` 的 48 维观测和12维动作，只改变地形、摩擦或外部扰动。
不带算法参数时加载当前生产 PPO；使用训练根目录时加载该目录记录的算法和检查点。Viewer
使用一个环境、种子42、默认600步，只用于人工观察，不会训练或覆盖检查点。

| 完整命令 | Viewer 环境与观察目的 |
|---|---|
| `make rl-visualize SCENARIO=flat_tracking` | `flat_tracking`：平整高摩擦地面，观察基础步态与速度跟踪 |
| `make rl-visualize SCENARIO=slope` | `slope`：三角网格坡地，观察上下坡和姿态稳定性 |
| `make rl-visualize SCENARIO=stairs` | `stairs`：上下台阶混合地形，观察抬脚高度和落脚 |
| `make rl-visualize SCENARIO=random_terrain` | `random_terrain`：坡地、粗糙坡、台阶和离散地形混合 |
| `make rl-visualize SCENARIO=push` | `push`：周期性横向外力，观察受扰后的恢复 |
| `make rl-visualize SCENARIO=low_friction` | `low_friction`：低摩擦压力环境，观察打滑与控制稳定性 |

列出或只检查场景：

```bash
make rl-visualize-list
make rl-visualize-dry-run SCENARIO=random_terrain
```

延长显示步数、指定其他检查点或显式指定 Preview 4 Python：

```bash
make rl-visualize SCENARIO=random_terrain STEPS=1200
make rl-visualize SCENARIO=stairs \
  CHECKPOINT_FILE=/绝对路径/model_300.pt
make rl-visualize SCENARIO=push \
  RL_PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python
```

默认命令会根据生产策略 manifest 查找并校验原始训练检查点。`CHECKPOINT_FILE` 只更换本次
Viewer 加载的检查点，不修改 `release/production.yaml`。

验证刚完成的可插拔算法训练时，使用统一训练根目录，无需查找时间戳子目录：

```bash
make rl-validate \
  ALGORITHM=a2c \
  LOG_ROOT=../../tmp/rl/a2c-smoke \
  SCENARIO=flat_tracking \
  STEPS=1200
```

把 `SCENARIO` 依次改为本节表中的六个场景，即可观察平地速度跟踪、坡地、台阶、随机地形、
推扰和低摩擦表现。训练方法、检查点和场景是三个独立选择；验证命令会拒绝
`ALGORITHM` 与 `training-result.json` 不一致的组合。

## 5. 训练制度与 Viewer 场景的关系

`ppo_base`、`dr0`、`dr1`、`dr2`、`dr3` 是训练制度，不是另外五个 Viewer 场景。本手册只
说明两者的边界；制度定义、训练命令、批次和预算只在[历史实验说明](EXPERIMENTS.md)中维护。
训练得到的 `model_*.pt` 可通过 `CHECKPOINT_FILE` 放入第 4 节任一场景观察。

## 6. 验收子条件和相关命令

### 6.1 运动动作

动作序列为 `suspended`、`stand`、`forward`、`reverse`、`lateral`、`yaw`。人工观察使用：

```bash
make visualize SCENARIO=locomotion
```

单项调试示例：

```bash
scripts/experiments/validate_policy_integration.sh --debug-scenario reverse
```

### 6.2 障碍条件

五项条件为 `no_obstacle_baseline`、`single_static_obstacle`、`narrow_passage`、
`slow_crossing_obstacle`、`complete_blockage`。下面的命令会在同一 GUI 中顺序执行：

```bash
make visualize SCENARIO=obstacle
```

### 6.3 感知状态

状态为 `normal`、`foreign_object`、`status_change`、`gauge_out_of_range`、
`smoke_fire_proxy`，使用：

```bash
make visualize SCENARIO=anomaly
```

### 6.4 系统故障

故障 ID 为 `sensor_interruption`、`message_delay`、`data_freeze`、`localization_jump`、
`road_blockage`、`action_delay`、`external_push`、`inference_stop`。普通生产启动拒绝故障注入；
受控仿真需要在终端 A 显式允许：

```bash
make system ALLOW_FAULT_INJECTION=1
```

然后在终端 B 每次注入一种故障：

```bash
make fault FAULT=sensor_interruption
```

### 6.5 四场景压力条件

`C0` 为正常条件，`C1` 为地形/摩擦/外力，`C2` 为障碍，`C3` 为传感器扰动，`C4` 为
CPU/GPU 和推理延迟压力。查看 M0 的四场景 40 回合计划：

```bash
make benchmark-plan TIER=M0 OUTPUT=../../tmp/benchmark-m0-plan.json
```

运行单个调试回合：

```bash
scripts/experiments/validate_four_scenes.sh \
  --debug-episode warehouse_park sensor_interruption
```

完整正式验收命令、批次要求和判定门槛只在[验收说明](ACCEPTANCE.md)中维护。人工可视化用于
检查现象，不能替代正式强化学习评测、故障审计或四场景验收。

## 7. 启动与停止注意事项

- Gazebo/RViz 命令使用系统 ROS Noetic Python；Isaac Gym 命令使用 `robotics_rl` Python 3.8。
- `make system` 和 `make visualize` 会创建独立会话目录；按启动终端中的 `Ctrl-C` 停止。
- 不要直接杀死 `roscore` 或关闭终端，否则可能留下 Gazebo master，影响下一场景。
- 窗口打不开时先运行对应 dry-run，再运行 `HEADLESS=1` 区分资源问题和图形驱动问题。
- `patrol` 是运动学任务回归；要观察抬脚应使用 `locomotion`、`integrated_patrol`、
  `make system` 或 Isaac Gym Viewer。
