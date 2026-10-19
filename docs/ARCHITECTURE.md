# QRS Patrol 架构说明

## 1. 架构目标

QRS Patrol 是一个统一的四足巡检系统，不按开发批次复制代码。生产系统、算法训练、仿真
验证和历史证据相互隔离，但通过稳定接口连接：训练端可以更换强化学习方法，运行端始终读取
经过验证的策略产物；工业场景只更换 world、map 和 route，不复制导航、感知或控制节点。

设计原则如下：

- 一个生产组合根：`configs/runtime/system.yaml`。
- 一个系统启动链：`Makefile` → `scripts/run_system.sh` → ROS launch。
- 一个运动策略发布入口：`release/production.yaml`。
- 一个强化学习任务环境，多种可插拔训练后端。
- Python 保存可测试的计算和协议，ROS 包负责消息、进程和仿真适配。
- 所有缓存、构建目录和运行日志进入工作区顶层 `tmp/`；源码目录不保存中间产物。

## 2. 系统数据流

```text
工业场景资源
  world + map + route
          │
          ▼
Gazebo / ANYmal C
  ├─ LiDAR、相机、IMU、关节、足端接触
  │                  │
  │                  ├─> I/O guard ─> AMCL ─> move_base/DWA
  │                  │                              │
  │                  ├─> 异常检测                   └─> 速度指令
  │                  │                                      │
  │                  └─> 健康监督 ───── safe-stop ──────────┤
  │                                                         ▼
  └────────────────────────────────────────────── 运动策略 + 安全限幅
                                                            │
                                                            ▼
                                                12 个关节控制器
```

Gazebo 原始话题与业务使用的受保护话题不能同名。运动策略只接收 IMU、关节、足端接触、
上一动作和导航速度命令，不订阅 Gazebo 真值。真值只允许进入独立验收探针。

## 3. 仓库顶层目录

```text
qrs-patrol/
├── configs/       生产、算法、可视化和实验配置
├── docs/          不重复职责的项目文档
├── experiments/   小型、可版本化的固定实验输入
├── fixed_samples/ 固定样本位置说明和兼容入口
├── interfaces/    跨模块数据契约和能力边界
├── release/       当前生产发布选择
├── reports/       报告位置说明，不保存运行缓存
├── ros_ws/        ROS Noetic catkin 源码工作区
├── runs/          不可随意改写的正式实验和验收证据
├── scripts/       系统、显示、构建及实验编排脚本
├── src/           与 ROS 解耦的 Python 业务代码
├── tests/         单元、协议、目录和启动链回归测试
├── Makefile       面向用户的统一命令入口
├── setup.cfg      Python 包、版本和控制台入口定义
├── setup.py       setuptools 启动文件
└── README.md      项目状态、快速入口和文档索引
```

### 3.1 `configs/`

| 路径 | 责任 |
|---|---|
| `configs/runtime/system.yaml` | 生产组合根；选择场景、组件、话题、安全监督和故障协议 |
| `configs/runtime/scenes.yaml` | 四个工业场景的 world、map、route 映射 |
| `configs/runtime/locomotion.yaml` | 策略频率、速度限制、低层控制、安全边界和运动验收门槛 |
| `configs/runtime/perception.yaml` | 异常类别、受控视觉规则和时间确认 |
| `configs/runtime/benchmark.yaml` | 四场景压力条件、回合预算和统一指标门槛 |
| `configs/algorithms/ppo.yaml` | 当前无状态 PPO 基线及其运行接口声明 |
| `configs/algorithms/a2c.yaml` | A2C 后端、固定训练参数覆盖和运行接口声明 |
| `configs/algorithms/ppo_lstm.yaml` | 循环 PPO 网络参数及禁止直接生产发布的接口声明 |
| `configs/algorithms/sac.yaml` | SAC 网络、经验回放、温度调节和双 Q 更新参数 |
| `configs/visual_scenarios.yaml` | Gazebo/RViz 功能演示注册表 |
| `configs/experiments/` | 可复现研究协议；不作为生产启动配置 |
| `configs/legacy_stack.yaml` | Python、PyTorch、CUDA、Isaac Gym 和外部仓库版本约束 |
| `configs/project.yaml` | 项目标识和总体范围 |

算法配置只覆盖训练器和网络参数，不复制机器人环境、奖励或场景。新增算法时增加一个配置文件，
并由训练后端注册器加载。

### 3.2 `docs/`

| 文件 | 唯一职责 |
|---|---|
| `USER_MANUAL.md` | 日常启动、停止、训练、验证和故障处理 |
| `SCENARIOS.md` | 所有工业、Gazebo/RViz 和 Isaac Gym 场景的完整启动命令 |
| `ARCHITECTURE.md` | 目录、依赖方向、数据流和关键文件职责 |
| `CONFIGURATION.md` | 参数所有权和修改后的检查顺序 |
| `DEVELOPMENT.md` | 添加算法、节点和场景的开发规则 |
| `EXPERIMENTS.md` | 历史研究协议和复现说明 |
| `ACCEPTANCE.md` | 正式验收门槛、证据和发布结论 |

目录或关键文件发生变化时，必须在同一次修改中更新本文件；运行命令发生变化时同步更新
`USER_MANUAL.md` 或 `SCENARIOS.md`，不能在多个文档复制同一张命令表。

### 3.3 `interfaces/`

这些 Markdown 文件是模块间契约，而不是实现说明：

- `locomotion.md`：观测、动作、关节顺序、控制频率和策略产物。
- `navigation.md`：TF、定位、速度命令和导航能力边界。
- `mission.md`：路线、检查点、恢复和任务摘要。
- `obstacle_avoidance.md`：障碍条件、碰撞和安全停车记录。
- `anomaly_detection.md`：异常类别、置信度、证据和事件结构。
- `system_safety.md`：健康状态、安全停车、故障与恢复。
- `visualization.md`：显示场景注册和启动器边界。

接口变化应先更新契约和测试，再修改实现和发布产物。

### 3.4 `release/`、`runs/`、`experiments/` 和 `fixed_samples/`

- `release/production.yaml` 指向当前生产策略、manifest、执行器网络和验收来源。
- `runs/` 保存正式训练、评测和系统验收证据；这些记录不参与日常源码导入。
- `experiments/fixed_samples/` 保存用于策略导出数值复验的小型固定输入。
- `fixed_samples/README.md` 保留兼容位置说明，避免使用者把固定样本误当运行缓存。
- `reports/README.md` 说明报告归档规则；临时报告仍写到顶层 `tmp/`。

### 3.5 `scripts/`

| 路径 | 责任 |
|---|---|
| `run_system.sh` | 完整系统的 shell 边界；加载 ROS、准备顶层临时目录并交给 Python 启动器 |
| `visualize.sh` | Gazebo/RViz 功能显示入口；解析场景名并调用显示编排器 |
| `build_ros.sh` | 把 catkin 的 build、devel 和日志隔离到工作区顶层 `tmp/` |
| `inject_fault.sh` | 受控仿真故障注入客户端，不负责开启注入权限 |
| `experiments/` | 正式实验批处理、采集、审计和续跑脚本；不能成为生产系统依赖 |
| `experiments/_p01_experiment_common.sh` | 实验脚本共享的环境、路径和失败处理函数 |

脚本只负责编排进程和传递参数；指标计算、协议校验和结论生成必须留在可单元测试的
`src/qrs_patrol/` 中。

### 3.6 `tests/`

测试文件按能力而非开发阶段组织：

- `test_algorithm_backends.py`：算法注册、配置隔离、循环网络参数和检查点索引。
- `test_training_visualize.py`、`test_evaluation.py`：强化学习场景、Viewer 和量化评测协议。
- `test_locomotion_integration.py`、`test_terrain_validation.py`：观测、动作、步态控制与地形安全。
- `test_navigation_validation.py`、`test_patrol_state_machine.py`、`test_obstacle_avoidance.py`：定位、
  路线和避障。
- `test_anomaly_detection.py`、`test_sensor_validation.py`：视觉异常和传感器/TF。
- `test_system_launcher.py`、`test_system_safety.py`：统一组合、故障和恢复。
- `test_scenario_catalog.py`、`test_production_layout.py`：场景资产、目录边界和文档约束。
- `test_benchmark*.py`：四工业场景的回合计划、原始记录和独立审计。

### 3.7 构建与入口文件

| 文件 | 责任 |
|---|---|
| `Makefile` | 稳定的人机操作接口；把短参数转换为 Python、ROS 或脚本调用 |
| `setup.cfg` | Python 包发现、版本、依赖元数据和控制台命令 |
| `setup.py` | 兼容 setuptools 的最小启动文件，不放业务配置 |
| `.gitignore` | 阻止缓存、构建产物和临时日志进入版本库 |
| `README.md` | 当前状态、最短快速入口和文档导航，不复制详细手册 |

## 4. Python 源码目录

```text
src/qrs_patrol/
├── benchmarking/   四场景计划、回合组装和独立审计
├── environment/    外部依赖和运行环境预检
├── locomotion/     策略契约、控制计算、推理和运动验收
├── navigation/     定位、障碍与巡检任务的纯 Python 逻辑
├── perception/     图像异常算法及独立验证
├── simulation/     Gazebo 模型、传感器和 TF 审计
├── system/         生产组合启动、安全状态与恢复
├── training/       Isaac Gym 训练、后端、评测、导出和报告
├── visualization/  Gazebo/RViz 显示启动编排
├── cli.py          仓库统一 Python CLI 路由
└── __main__.py     `python -m qrs_patrol` 入口
```

### 4.1 `locomotion/` 关键文件

| 文件 | 责任 |
|---|---|
| `contract.py` | 48 维观测、12 维动作、缩放、频率和固定样本验收常量 |
| `control.py` | 速度限幅、死区、转向适配、关节目标限幅和腿式里程计 |
| `policy.py` | 将预处理、Actor 和关节目标计算封装为 TorchScript |
| `inference.py` | 独立进程加载策略、固定样本数值对比和延迟基准 |
| `validation.py` | Gazebo 运动场景结果重算和安全检查 |
| `terrain.py` | 坡地、台阶和低摩擦结果检查 |

运行时不得依赖 `training/`；它只读取已经导出的策略与 manifest。

### 4.2 `training/` 关键文件

```text
training/
├── backends/
│   ├── __init__.py 对外暴露稳定的后端注册接口
│   ├── base.py     后端适配器及 Runner 状态重置契约
│   ├── registry.py 读取算法配置并按 backend 字段创建适配器
│   ├── ppo.py      完整裁剪 PPO 算法及 rsl_rl OnPolicyRunner 适配器
│   ├── ppo_lstm.py 显式循环 PPO 类及循环策略约束
│   ├── a2c.py      复用项目 PPO rollout/storage 的 A2C 更新目标
│   └── sac.py      独立 SAC、双 Q、经验回放和 off-policy Runner
├── runner.py       统一训练入口和训练结果索引
├── evaluate.py     在 Isaac Gym 中执行独立量化评测
├── evaluation.py   六种共享场景参数和指标聚合
├── visualize.py    检查点解析与交互 Viewer
├── export.py       策略导出、固定样本和 manifest
├── robustness.py   域随机化训练制度定义
├── robust_runtime.py 将训练制度注册为临时 Isaac Gym 任务
├── ablation.py     奖励消融定义
├── metrics.py      TensorBoard 训练指标提取
└── reports/        消融与鲁棒性报告生成
```

算法选择流程：

```text
ALGORITHM 参数
  -> configs/algorithms/<name>.yaml
  -> training.backends.registry
  -> 复制并覆盖 train_cfg
  -> legged_gym 共享环境
  -> 选定 Runner/算法/网络
  -> model_*.pt + training-result.json
  -> 同一 Viewer 和评测器
```

当前注册：

- `ppo`：无状态 MLP PPO，兼容当前生产导出接口。
- `a2c`：无状态同步 Advantage Actor-Critic，保持相同 48×12 接口。
- `ppo_lstm`：带 LSTM 状态的 PPO，可训练和可视化；在生产推理支持循环状态前禁止发布。
- `sac`：无状态 Soft Actor-Critic，使用独立经验回放和双 Q Runner；当前只允许训练、评测和
  Isaac Gym 可视化，尚未进入生产导出链。

配置目录只列出已经具备可执行实现和检查点加载链路的算法。`td3.yaml`、`rma.yaml`、
`dreamwaq.yaml`、`amp.yaml` 不作为空占位文件提前创建，否则 `make rl-algorithms` 会把尚不能
训练的方法错误地展示给使用者。实现新家族时先增加后端代码和测试，再增加同名配置。

`ppo.py::PPO` 是项目内维护的算法实现，包含 transition 采集、GAE 回报、裁剪策略目标、裁剪
价值目标、熵正则、KL 自适应学习率和梯度裁剪；固定的 `rsl_rl` 继续提供
`OnPolicyRunner`、Actor-Critic 和 rollout storage。`ppo_lstm.py::PPOLSTM` 复用相同 PPO
目标，但强制使用 `ActorCriticRecurrent`；隐藏状态、序列 mask 与回合结束重置由 PPO 和
固定 storage 协同处理。A2C 复用同一外壳并替换更新目标。

PPO/A2C/PPO-LSTM 经 `ppo.py` 中的适配器进入固定 `OnPolicyRunner`；SAC 经 `sac.py` 进入
独立 off-policy Runner。两条链共享外层 `runner.py`、场景配置、`training-result.json` 和
Viewer，但不共享 rollout storage 或优化目标。

`training-result.json` 是训练根目录的稳定索引，记录算法、检查点和运行子目录。Viewer 根据
它定位带时间戳的检查点，因此使用者不需要手工搜索训练目录。

### 4.3 其他领域关键文件

| 文件 | 责任 |
|---|---|
| `benchmarking/campaign.py` | 生成四场景回合计划并从原始结果重新计算结论 |
| `benchmarking/episode.py` | 单回合结果、跌倒、资源和恢复指标组装 |
| `environment/preflight.py` | 检查固定外部仓库、版本、硬件和已有恢复证据 |
| `navigation/mission.py` | 路线状态机、检查点记录与恢复 |
| `navigation/obstacles.py` | 障碍场景协议、间距和碰撞审计 |
| `perception/anomaly.py` | 与 ROS 解耦的异常分类和时间确认 |
| `perception/validation.py` | 数据划分、预测和 Macro-F1 审计 |
| `simulation/gazebo.py` | 模型、控制器和 Gazebo 稳定性预检 |
| `simulation/sensors.py` | TF、频率、时间戳、方向和回放审计 |
| `system/launcher.py` | 读取组合配置、校验文件、计算指纹并生成最终 roslaunch |
| `system/safety.py` | 健康状态机、安全停车和有限恢复 |
| `visualization/launcher.py` | 从显示注册表生成 Gazebo/RViz 启动命令 |

## 5. ROS 工作区

```text
ros_ws/src/
├── qrs_patrol_bringup/     场景、仿真启动和 RViz
├── qrs_patrol_control/     策略节点、关节控制和腿式里程计
├── qrs_patrol_description/ ANYmal C URDF、网格和许可证
├── qrs_patrol_navigation/  AMCL、move_base、DWA 和巡检节点
├── qrs_patrol_perception/  图像算法的 ROS 适配
└── qrs_patrol_system/      I/O guard、健康监督、故障和系统组合
```

### 5.1 `qrs_patrol_bringup/`

- `launch/`：基础仿真、传感器、场景和功能组合。
- `rviz/`：显示布局。
- `scenes/industrial/<scene_id>/`：每个工业场景自包含 `world.world`、`map.yaml`、
  `map.pgm` 和 `patrol_route.yaml`。
- `scenes/functional/`：可复用的平地、传感器和单功能 world。
- `worlds/experiments/`：只供固定实验使用的 world，不作为生产场景资源。

四个工业场景目录是：

```text
scenes/industrial/
├── substation_room/
├── manufacturing_floor/
├── warehouse_park/
└── underground_passage/
```

修改碰撞几何或可通行区域时，必须同步修改同目录地图和路线。

### 5.2 `qrs_patrol_control/`

- `scripts/locomotion_policy_node.py`：组装观测、执行 TorchScript、限制动作并发布关节目标。
- `config/position_controllers.yaml`：Gazebo 位置控制器 PID。
- `config/effort_controllers.yaml`：受控对比使用的力矩控制器。
- `launch/locomotion.launch`：运动策略、控制器和状态估计组合。

### 5.3 其余 ROS 包

- `qrs_patrol_description/urdf/qrs_anymal_c.urdf.xacro` 是机器人描述入口；`models/anymal_c/`
  保存上游资产来源和许可证，其他包只引用，不复制模型。
- `qrs_patrol_navigation/config/` 拥有 AMCL、move_base、DWA 与 costmap 参数；
  `launch/integrated_patrol.launch` 组合定位、规划、运动和巡检；`scripts/patrol_node.py`
  是 ROS 路线状态机适配器。
- `qrs_patrol_perception/scripts/anomaly_detector_node.py` 把相机消息转换成稳定异常事件；
  `anomaly_scene_player.py` 只提供受控演示输入。
- `qrs_patrol_system/scripts/fault_io_guard_node.py` 隔离原始和受保护 I/O；
  `system_health_node.py` 发布健康状态并执行安全停车/恢复；`launch/system.launch` 是完整 ROS
  组合入口。

## 6. 启动链与配置所有权

```text
Makefile
  ├─ system       -> scripts/run_system.sh -> system.launch
  ├─ visualize    -> scripts/visualize.sh  -> 功能 launch
  ├─ rl-train     -> training.runner       -> 可插拔算法后端
  └─ rl-validate  -> training.visualize    -> Isaac Gym Viewer
```

生产链：

```text
configs/runtime/system.yaml
  -> configs/runtime/scenes.yaml
  -> release/production.yaml
  -> qrs_patrol.system.launcher
  -> qrs_patrol_system/launch/system.launch
  -> navigation + perception + locomotion + safety
```

组件参数只在所属文件维护。组合根只能选择组件，不能复制运动、导航或感知内部参数。

## 7. 依赖方向

```text
training ──只通过策略产物──> locomotion

environment   simulation   navigation   perception   locomotion
      \           |             |            |           /
       \----------+-------------+------------+----------/
                              |
                       benchmarking
                              |
                    system / visualization
                              |
                         ROS 适配层
```

- 生产领域包不得反向导入 `training` 或历史实验代码。
- `perception` 是图像算法，`visualization` 是窗口和进程编排，二者不能混用。
- ROS 节点不得承载可独立测试的核心计算。
- 外部 `isaacgym`、`legged_gym` 和 `rsl_rl` 保持固定版本，不复制进本仓库。

## 8. 稳定接口与扩展边界

- 无状态运动策略：48 维观测、12 维动作、50 Hz。
- 循环策略：必须声明隐藏状态接口；未完成运行端状态重置和导出验收前不能发布。
- 导航到运动：`geometry_msgs/Twist`，生产话题 `/p01/cmd_vel_nav`。
- TF：单一 `map → odom → base_footprint` 链。
- 路线：map frame 中的有序检查点、到达容差和必需标记。
- 感知：类别、置信度、时间、位姿和证据路径。
- 安全：`NORMAL`、`WARNING`、`DEGRADED`、`SAFE_STOP`、`RECOVERY`、`ABORTED`。

添加新强化学习算法时，增加 `configs/algorithms/<name>.yaml` 和对应后端实现；如果
算法保持无状态 48×12 接口，ROS/Gazebo 控制链无需变化。需要观测历史、图像、特权信息或
分层策略时，必须先版本化 `interfaces/locomotion.md`，再扩展导出器和运行节点。

所有场景名称、用途和完整启动命令只在[场景手册](SCENARIOS.md)维护；日常训练、验证、
启动和停止流程见[使用手册](USER_MANUAL.md)。
