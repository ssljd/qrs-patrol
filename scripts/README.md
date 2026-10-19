# 脚本入口说明

`scripts/` 只负责编排进程、隔离环境和传递参数；指标计算与协议校验位于
`src/qrs_patrol/`。日常用户优先调用 Makefile，只有调试单个协议时才直接运行脚本。

## 日常脚本

| 脚本 | Makefile 入口 | 作用 |
|---|---|---|
| `run_system.sh` | `make system` | 启动完整生产组合 |
| `visualize.sh` | `make visualize SCENARIO=<名称>` | 启动 Gazebo/RViz 功能场景 |
| `build_ros.sh` | `make ros-build` | 隔离构建 ROS 工作区 |
| `inject_fault.sh` | `make fault FAULT=<故障>` | 向已允许注入的仿真发送故障 |

完整系统、场景、训练和 Viewer 命令见 `docs/USER_MANUAL.md` 与
`docs/SCENARIOS.md`。

## 批量实验脚本

| 脚本 | 作用 | 是否使用 GPU |
|---|---|---|
| `train_reward_ablations.sh` | 三种单变量奖励消融、每种三种子训练 | 是 |
| `evaluate_reward_ablations.sh` | 对有效消融检查点运行六场景评测 | 是 |
| `audit_reward_ablations.py` | 独立重算消融报告和完整性 | 否 |
| `train_robustness_stages.sh` | 依次训练 DR0～DR3 鲁棒制度 | 是 |
| `evaluate_robustness_stages.sh` | 对鲁棒检查点运行六场景评测 | 是 |
| `export_and_verify_policy.sh` | 导出 TorchScript、固定样本并独立复验 | 采样时使用 |
| `select_and_export_policy.sh` | 根据冻结规则选择并导出策略 | 采样时使用 |
| `validate_ros_gazebo.sh` | 模型、控制器、传感器、稳定性和实时率 | 否 |
| `validate_tf_sensors.sh` | TF、频率、方向、时间戳和 rosbag 回放 | 否 |
| `validate_navigation.sh` | 建图、AMCL、轨迹误差和重定位 | 否 |
| `validate_patrol_mission.sh` | 四点路线、暂停/继续和重启恢复 | 否 |
| `validate_obstacle_avoidance.sh` | DWA、五类障碍、碰撞和重规划 | 否 |
| `validate_anomaly_detection.sh` | 数据隔离、逐类指标和 Macro-F1 | 否 |
| `validate_policy_integration.sh` | 策略回放、站立和四向运动 | 否 |
| `validate_terrain.sh` | 坡地、台阶和低摩擦 | 否 |
| `validate_integrated_patrol.sh` | 定位、规划、PPO 和巡检闭环 | 否 |
| `validate_fault_recovery.sh` | 八类故障、分级响应、停车和恢复 | 否 |
| `validate_four_scenes.sh` | 四工业场景回合、连续运行和独立审计 | 有界 GPU 负载 |
| `compute_benchmark_load.py` | 生成有界 CPU/CUDA 压力 | 按参数 |

## 推荐执行顺序

研究训练、量化评测和导出：

```bash
make ablation-train-batch BATCH_ID=<新批次>
make ablation-eval-batch BATCH_ID=<同一批次>
make ablation-audit BATCH_ID=<同一批次> REPORT=<报告.json>

make robustness-train-batch BATCH_ID=<新批次>
make robustness-eval-batch BATCH_ID=<同一批次>
make policy-export-batch BATCH_ID=<新批次>
```

ROS/Gazebo 能力回归：

```bash
make gazebo-validate BATCH_ID=<新批次>
make sensors-validate BATCH_ID=<新批次>
make navigation-validate BATCH_ID=<新批次>
make mission-validate BATCH_ID=<新批次> NAVIGATION_BATCH_ID=<导航批次>
make obstacle-validate BATCH_ID=<新批次> NAVIGATION_BATCH_ID=<导航批次>
make anomaly-validate BATCH_ID=<新批次>
```

运动到完整系统验收：

```bash
make locomotion-validate BATCH_ID=<运动批次>
make terrain-validate BATCH_ID=<地形批次> M0_BATCH_ID=<运动批次>
make integrated-patrol-validate BATCH_ID=<巡检批次> \
  M0_BATCH_ID=<运动批次> TERRAIN_BATCH_ID=<地形批次>
make safety-validate BATCH_ID=<安全批次> \
  M0_BATCH_ID=<运动批次> TERRAIN_BATCH_ID=<地形批次> \
  PATROL_BATCH_ID=<巡检批次>
make benchmark-validate BATCH_ID=<四场景批次>
```

四场景计划与独立复核：

```bash
make benchmark-plan TIER=M0 OUTPUT=../../tmp/benchmark-plan.json
make benchmark-audit RESULTS=<原始结果目录> \
  OUTPUT=../../tmp/benchmark-audit.json
```

正式命令要求新批次并可能要求干净工作树；脚本拒绝覆盖已有正式结果。人工现象检查不能替代
独立审计。

## 调试、续跑和输出

- 支持 `--dry-run` 的批量脚本只打印解析计划，不启动 GPU 任务。
- 支持 `--debug` 的验证脚本允许调试工作树，产物只写入工作区顶层 `tmp/`。
- 四场景脚本使用 `--resume` 时会核对冻结计划、配置指纹和既有回合身份；不接受手工补写。
- `WORKSPACE_TMP` 默认解析到工作区顶层 `tmp/`，可显式指定同一目录的绝对路径。
- `monitor_training_temperature.sh` 只监控已启动训练；高温时暂停、降温后恢复，不负责启动训练。
- 正式证据写入 `runs/P01/`；catkin build/devel、ROS/Gazebo 日志、Python 缓存和中断批次
  都留在 `tmp/`。

冻结预算、门槛和当前结论见 `docs/EXPERIMENTS.md` 与 `docs/ACCEPTANCE.md`，不在本文件重复。
