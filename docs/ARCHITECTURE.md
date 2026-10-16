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
| `configs/runtime/` | 生产系统的组合、场景、验收、运动、路线、地图和感知参数 |
| `release/` | 选择已验收策略和证据的发布清单 |
| `src/qrs_patrol/` | 与 ROS 解耦的算法、校验、启动编排和审计逻辑 |
| `ros_ws/src/qrs_patrol_bringup` | Gazebo 世界、机器人生成和基础仿真 launch |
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
  -> qrs_patrol.system_launcher
  -> configs/runtime/system.yaml
  -> release/production.yaml
  -> qrs_patrol_system/launch/system.launch
  -> integrated_patrol.launch + perception + health supervision
  -> locomotion.launch + simulation.launch
```

`system_launcher` 在启动前验证所有组件文件和发布产物，计算组合指纹，然后把每次运行输出
定向到工作区顶层 `tmp/system/`。正式 E16 审计会记录同一套配置指纹。

## 四场景统一方式

`configs/runtime/scenes.yaml` 只映射场景的 world、map 和 route。策略、ANYmal C、
定位、规划、感知和安全监督始终由同一个 `system.launch` 组合。启动器会在启动前
校验场景资源，所以切换场景不会绕过生产配置和发布清单。

`configs/runtime/benchmark.yaml` 固定 M0/M1 预算、C0～C4 覆盖和指标门槛。
`qrs_patrol.benchmark` 是与 ROS 解耦的计划/审计层，只从每回合原始记录重算结论，
不会把评测真值反馈给策略或导航。

## 稳定接口

- 策略输入：48 维观测；策略输出：12 维动作。
- 导航到运动：`geometry_msgs/Twist`，生产话题 `/p01/cmd_vel_nav`。
- 路线：map frame 中的有序检查点、到达容差和必需检查标记。
- 感知：包含类别、置信度、时间、位姿和证据路径的异常事件。
- 安全：`NORMAL`、`WARNING`、`DEGRADED`、`SAFE_STOP`、`RECOVERY`、`ABORTED`。

详细消息与能力边界保留在 `interfaces/`。替换算法应保持这些接口；若必须修改接口，应先
更新接口文档和测试，再修改生产适配层。
