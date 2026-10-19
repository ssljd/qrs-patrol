# 生产配置手册

## 配置优先级

生产组合从 `configs/runtime/system.yaml` 开始。它引用组件配置和发布清单；组件内部参数
只在所属文件维护，禁止把同一参数复制到多个配置中。

| 修改目标 | 文件 |
|---|---|
| 切换发布策略或 actuator | `release/production.yaml` |
| 系统开关、话题、健康阈值、恢复与故障协议 | `configs/runtime/system.yaml` |
| 场景 world/map/route 映射和默认场景 | `configs/runtime/scenes.yaml` |
| 四场景 M0/M1 回合、条件和验收门槛 | `configs/runtime/benchmark.yaml` |
| 强化学习方法、Runner、网络类型和算法超参数覆盖 | `configs/algorithms/<算法名>.yaml` |
| PPO 频率、命令限制、PD、安全边界 | `configs/runtime/locomotion.yaml` |
| 巡检点、到达容差、检查动作 | `ros_ws/src/qrs_patrol_bringup/scenes/industrial/<场景ID>/patrol_route.yaml` |
| 地图分辨率、原点和地图图像 | `ros_ws/src/qrs_patrol_bringup/scenes/industrial/<场景ID>/map.yaml`、`map.pgm` |
| 异常类别、颜色规则、时间确认 | `configs/runtime/perception.yaml` |
| AMCL | `ros_ws/src/qrs_patrol_navigation/config/amcl.yaml` |
| move_base | `ros_ws/src/qrs_patrol_navigation/config/move_base.yaml` |
| DWA | `ros_ws/src/qrs_patrol_navigation/config/dwa_local_planner.yaml` |
| costmap | `global_costmap.yaml`、`local_costmap.yaml`、`costmap_common.yaml` |
| 关节控制器 | `ros_ws/src/qrs_patrol_control/config/*_controllers.yaml` |

## 组合根

`system.yaml` 的主要区段：

- `stack`：固定 Isaac Gym Preview 4、ROS Noetic、Gazebo 11 和 ANYmal C。
- `components`：生产文件的唯一引用表；路径必须留在仓库范围内且真实存在。
- `runtime`：默认场景、机器人名、frame 和 GUI/任务默认开关。
- `topics.raw`：仿真原始输入；`topics.guarded`：业务节点使用的隔离输入。
- `health.signals`：话题超时与严重度。
- `health.rules`：跳变、动作、IMU、协方差和加速度边界。
- `health.resources`：CPU、内存、GPU、磁盘阈值。
- `health.recovery`：稳定窗口和最大恢复次数。
- `faults`：白名单故障、持续时间和预期状态。
- `acceptance`：正式故障恢复验收阈值。

不得让 raw 与 guarded 话题重名，也不得删除必需故障或资源指标。加载器会拒绝这些配置。
默认场景必须与 `scenes.yaml` 一致，所有场景路径必须留在仓库内且文件存在。
导航命令“源节点暂时没有发布”和“I/O guard 延迟了已有命令”使用不同门槛：前者允许
move_base 清图与重规划，连续 6 秒后进入 `DEGRADED`，并由运动策略自身的命令超时保持
零速；后者仍按 0.35 秒严格延迟阈值触发锁存 `SAFE_STOP`。

## 场景和验收矩阵

所有场景ID、用途、启动与可视化命令见[`SCENARIOS.md`](SCENARIOS.md)。生产工业场景、
Gazebo功能场景和Isaac Gym训练评测场景分别由不同配置拥有，修改时不得复制参数。

场景 ID 为 `substation_room`、`manufacturing_floor`、`warehouse_park` 和
`underground_passage`。修改可通行结构时，必须同步地图和路线，并重跑定位、避障、巡检与
四场景总体验收。
四个生产场景分别位于
`ros_ws/src/qrs_patrol_bringup/scenes/industrial/<场景ID>/`；每个目录必须同时包含
`world.world`、`map.yaml`、`map.pgm` 和 `patrol_route.yaml`，SDF 内部 world 名必须与场景
ID 一致。全部场景用途和命令只在[`SCENARIOS.md`](SCENARIOS.md)维护。

M0 每场景 10 回合、不少于 3 个种子；M1 每场景 30 回合、不少于 5 个种子。
一个场景的回合总数在 C0～C4 之间分配，不是每个种子重复总数。门槛只在
`benchmark.yaml` 维护，审计器重算覆盖、比率、最大值和 Macro-F1。每回合必须记录
`profile`、`applied_perturbations` 和逐项 `perturbation_evidence`；条件名称本身不作为扰动
已实施的证据。M0 每个条件恰有两个 profile，二者的扰动并集覆盖该条件全部要求。

六个强化学习场景的冻结参数由 `src/qrs_patrol/training/evaluation.py` 拥有，并由正式
Evaluator和交互Viewer共同调用。修改 `scenario_settings()` 后必须同时重跑单元测试、
六场景评测和 `make rl-visualize-dry-run SCENARIO=<场景>`，不能只更新文档。

算法配置与场景配置正交：`configs/algorithms/` 只决定训练方法，不能改变地形、奖励、机器人
资产或观测顺序。当前可选算法可用 `make rl-algorithms` 查看。算法配置名称就是
`ALGORITHM` 参数值；新增或删除配置时必须同步更新后端测试和架构文档。

PPO家族配置覆盖 rollout 和优化器字段；SAC配置另外拥有 replay capacity/device、学习预热、
batch、双Q软更新系数和温度参数。经验回放默认使用CPU以限制显存占用。不要把PPO环境规模
直接当作SAC默认值，算法对比时同时记录 transition 数、梯度更新数、种子和训练时长。

## 运动配置

`locomotion.yaml` 分为 `policy`、`command`、`state`、`safety` 和 `acceptance`。日常算法优化
通常只修改前三项；增大速度、关节范围或力矩前必须重新进行地形、巡检和故障恢复验收。

策略文件的 SHA-256、观测顺序和动作缩放属于发布契约。更换策略时不要只覆盖 `policy.pt`：
应生成新的 manifest、复验数值一致性，在 `runs/` 保存证据，再更新
`release/production.yaml`。

## 路线、地图与规划

路线和地图均使用 `map` frame，并由各自工业场景目录拥有。`map.yaml` 的 `image` 使用同目录
相对路径 `map.pgm`；路线中的必需检查点不能静默跳过。更换地图后必须同步检查路线坐标、
AMCL 初始位姿和 costmap 尺寸；更换 DWA 参数后至少复验动态避障与完整巡检。

## 修改后的检查顺序

```bash
make test
make system-dry-run HEADLESS=1
make visualize-dry-run SCENARIO=integrated_patrol
make system HEADLESS=1
make system
```

调试日志写入工作区顶层 `tmp/`。只有冻结配置、干净提交和完整审计的结果才能写入
`runs/` 并成为新的生产发布来源。
