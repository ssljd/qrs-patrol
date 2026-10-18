# QRS Patrol 架构说明

## 目标

生产代码以功能分层，不再按 E01～E17 阶段复制入口。阶段编号仅用于历史实验和证据追溯。
系统组合根 `configs/runtime/system.yaml` 只选择组件，不复制组件内部算法参数。

## 运行数据流

```text
Gazebo / ANYmal C
  ├─ 原始传感器 ─> I/O guard ─> AMCL + move_base/DWA ─> 巡检状态机
  │                       │                │                    │
  │                       │                └─ 速度命令 ─────────┤
  │                       └─ 异常检测                         │
  └─ 关节/IMU/接触 ──────────────────────> PPO locomotion ─> 关节控制器
                              │                       ▲
                              └─ health supervisor ──┘ safe-stop/recovery
```

原始话题和受保护话题不能同名。业务节点只消费 `/p01/io/*` 受保护输入；故障注入不会修改
Gazebo 原始传感器。健康监督可以请求 locomotion safe-stop，但不能绕过 locomotion 的
关节、速度、倾角和机体高度限制。

## 目录职责

| 目录 | 职责 |
|---|---|
| `configs/runtime/` | 生产系统的组合、场景注册、验收、运动和感知参数 |
| `release/` | 选择已验收策略和证据的发布清单 |
| `src/qrs_patrol/locomotion/` | 运动接口、观测/限幅/里程计、策略封装及地形验收 |
| `src/qrs_patrol/navigation/` | 巡检状态机、障碍处理、定位和任务验收 |
| `src/qrs_patrol/perception/` | 计算机视觉异常检测及独立验收 |
| `src/qrs_patrol/training/` | Isaac Gym/PPO 训练、评测、导出、消融和鲁棒性报告 |
| `src/qrs_patrol/simulation/` | Gazebo 模型与传感器链审计 |
| `src/qrs_patrol/benchmarking/` | 四场景计划、逐回合组装和独立审计 |
| `src/qrs_patrol/system/` | 最终生产启动和安全状态机 |
| `src/qrs_patrol/visualization/` | Gazebo/RViz 场景注册和启动编排，不包含视觉识别算法 |
| `src/qrs_patrol/environment/` | Isaac Gym、ROS 和外部仓库环境预检 |
| `src/qrs_patrol/experiments/` | 必须保留的历史实验专用审计，不作为生产入口 |
| `ros_ws/src/qrs_patrol_bringup` | 自包含工业场景、功能/实验 world、机器人生成和基础仿真 launch |
| `ros_ws/src/qrs_patrol_control` | 策略观测、命令限制、关节控制和腿式里程计 |
| `ros_ws/src/qrs_patrol_navigation` | AMCL、move_base/DWA、路线任务 |
| `ros_ws/src/qrs_patrol_perception` | 图像算法到 ROS 事件接口的适配 |
| `ros_ws/src/qrs_patrol_system` | I/O 隔离、健康状态、安全停车和恢复 |
| `configs/experiments/`、`scripts/experiments/` | 可复现但不属于生产入口的阶段实验 |
| `tests/` | 算法、协议和生产目录边界回归 |

## 生产启动链

```text
make system
  -> scripts/run_system.sh
  -> qrs_patrol.system.launcher
  -> configs/runtime/system.yaml
  -> release/production.yaml
  -> qrs_patrol_system/launch/system.launch
  -> integrated_patrol.launch + perception + health supervision
  -> locomotion.launch + simulation.launch
```

`qrs_patrol.system.launcher` 在启动前验证所有组件文件和发布产物，计算组合指纹，然后把每次运行输出
定向到工作区顶层 `tmp/system/`。正式 E16 审计会记录同一套配置指纹。

## Python 包依赖方向

```text
training ──导出──> policy.pt ──加载──> locomotion
                                      │
simulation  navigation  perception  locomotion
          \       |          |       /
           \------ benchmarking ----/
                       |
                 system / visualization
                       |
                   ROS 适配层
```

生产领域包不得反向依赖 `training` 或 `experiments`。`perception` 表示图像算法，
`visualization` 仅表示 Gazebo/RViz 展示；二者不能混用。ROS 消息转换继续留在
`ros_ws/src/`，可独立测试的计算、协议和审计逻辑留在 `src/qrs_patrol/`。

## 四场景统一方式

`configs/runtime/scenes.yaml` 只映射场景的 world、map 和 route。策略、ANYmal C、
定位、规划、感知和安全监督始终由同一个 `system.launch` 组合。启动器会在启动前
校验场景资源，所以切换场景不会绕过生产配置和发布清单。

生产场景统一位于 `qrs_patrol_bringup/scenes/industrial/<场景ID>/`，每个目录自包含
`world.world`、`map.yaml`、`map.pgm` 和 `patrol_route.yaml`；SDF 内部 world 名与场景 ID
相同。四个场景拥有不同的空间尺度、碰撞几何、栅格地图和路线，测试会拒绝再次退化为同一
布局的改名副本。可复用平地和传感器 world 放在 `scenes/functional/`，冻结验收 world 只
放在 `worlds/experiments/`，不得被生产场景直接引用。

`configs/runtime/benchmark.yaml` 固定 M0/M1 预算、C0～C4 覆盖和指标门槛。
`qrs_patrol.benchmarking.campaign` 是与 ROS 解耦的计划/审计层，只从每回合原始记录重算结论，
不会把评测真值反馈给策略或导航。

## 场景分层

项目场景由三个互不替代的入口管理：`configs/runtime/scenes.yaml` 管理4个完整工业系统，
`configs/visual_scenarios.yaml` 管理12个Gazebo/RViz组件演示，
`qrs_patrol.training.evaluation` 管理6个Isaac Gym训练评测环境。工业场景通过
`make system SCENE=...` 启动，Gazebo功能场景通过 `make visualize SCENARIO=...` 启动，
强化学习场景通过 `make rl-visualize SCENARIO=...` 启动。完整映射见
[`SCENARIOS.md`](SCENARIOS.md)。

Isaac Gym Viewer只复用场景配置和检查点，不参与生产ROS数据流，也不生成正式验收结论。
训练制度 `ppo_base/dr0～dr3` 描述随机化如何逐层加入；六个Viewer场景描述策略被放到什么
环境中观察，二者不能混为同一维度。

## 稳定接口

- 策略输入：48 维观测；策略输出：12 维动作。
- 导航到运动：`geometry_msgs/Twist`，生产话题 `/p01/cmd_vel_nav`。
- 路线：map frame 中的有序检查点、到达容差和必需检查标记。
- 感知：包含类别、置信度、时间、位姿和证据路径的异常事件。
- 安全：`NORMAL`、`WARNING`、`DEGRADED`、`SAFE_STOP`、`RECOVERY`、`ABORTED`。

详细消息与能力边界保留在 `interfaces/`。替换算法应保持这些接口；若必须修改接口，应先
更新接口文档和测试，再修改生产适配层。
