# 生产配置手册

## 配置优先级

生产组合从 `configs/runtime/system.yaml` 开始。它引用组件配置和发布清单；组件内部参数
只在所属文件维护，禁止把同一参数复制到多个配置中。

| 修改目标 | 文件 |
|---|---|
| 切换发布策略或 actuator | `release/production.yaml` |
| 系统开关、话题、健康阈值、恢复与故障协议 | `configs/runtime/system.yaml` |
| PPO 频率、命令限制、PD、安全边界 | `configs/runtime/locomotion.yaml` |
| 巡检点、到达容差、检查动作 | `configs/runtime/patrol_route.yaml` |
| 地图分辨率、原点和地图图像 | `configs/runtime/warehouse_map.yaml` |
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
- `runtime`：世界、机器人名、frame 和 GUI/任务默认开关。
- `topics.raw`：仿真原始输入；`topics.guarded`：业务节点使用的隔离输入。
- `health.signals`：话题超时与严重度。
- `health.rules`：跳变、动作、IMU、协方差和加速度边界。
- `health.resources`：CPU、内存、GPU、磁盘阈值。
- `health.recovery`：稳定窗口和最大恢复次数。
- `faults`：白名单故障、持续时间和预期状态。
- `acceptance`：正式故障恢复验收阈值。

不得让 raw 与 guarded 话题重名，也不得删除必需故障或资源指标。加载器会拒绝这些配置。

## 运动配置

`locomotion.yaml` 分为 `policy`、`command`、`state`、`safety` 和 `acceptance`。日常算法优化
通常只修改前三项；增大速度、关节范围或力矩前必须重新进行地形、巡检和故障恢复验收。

策略文件的 SHA-256、观测顺序和动作缩放属于发布契约。更换策略时不要只覆盖 `policy.pt`：
应生成新的 manifest、复验数值一致性，在 `runs/` 保存证据，再更新
`release/production.yaml`。

## 路线、地图与规划

路线和地图均使用 `map` frame。路线中的必需检查点不能静默跳过。更换地图后必须同步
检查路线坐标、AMCL 初始位姿和 costmap 尺寸；更换 DWA 参数后至少复验动态避障与完整巡检。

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
