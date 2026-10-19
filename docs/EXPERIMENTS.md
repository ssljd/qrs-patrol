# 实验与复现说明

本目录之外的 `configs/experiments/`、`scripts/experiments/`、ROS 包内 `experiments/` 和
`runs/P01/` 保存冻结研究协议及证据。它们与生产启动链隔离：`make system` 只读取功能化生产
配置和 `release/production.yaml`。

## 1. 实验类型

| 类型 | 目的 | 入口 |
|---|---|---|
| 训练链路 | 小规模确认环境、反向传播和检查点 | `make rl-train ...` |
| 奖励消融 | 单变量比较 orientation、速度跟踪和动作平滑奖励 | `make ablation-*-batch` |
| 鲁棒训练 | 比较 DR0～DR3 累积域随机化制度 | `make robustness-*-batch` |
| 六场景评测 | 平地、坡地、台阶、随机地形、推扰和低摩擦 | `make eval-suite ...` |
| 策略导出 | TorchScript、固定样本、manifest 和独立推理 | `make policy-export-batch` |
| ROS 能力回归 | 模型、传感器、导航、任务、避障、感知和运动 | 功能化 `*-validate` 入口 |
| 系统验收 | 故障恢复、四工业场景和连续运行 | `make safety-validate`、`make benchmark-validate` |

训练制度 `ppo_base`、`dr0`、`dr1`、`dr2`、`dr3` 不是 Viewer 场景。任一制度产生的检查点
都应放进同一套六场景中比较，避免把训练分布变化误当成测试场景变化。

## 2. 复现原则

- 固定 Isaac Gym Preview 4、Python 3.8、PyTorch/CUDA、`legged_gym` 提交和 `rsl_rl` 版本。
- 一次比较只改变声明的算法或变量；任务、观测、动作、预算、种子和评测器保持一致。
- 先完成 64 环境链路检查，再按 512、1024、2048 做显存容量验证。
- 正式训练至少使用种子 0、1、2；不能依据单次最高 reward 挑选策略。
- 无窗口量化评测与 GUI 人工复核分开；Viewer 不能产生正式成功率。
- 新结果使用新批次，脚本拒绝覆盖旧目录；历史 `runs/` 保持不可变。

## 3. 常用入口

单算法训练、验证和 Viewer 命令在 `USER_MANUAL.md`。批量研究和系统验收命令在
`scripts/README.md`。所有工业、Gazebo/RViz 和 Isaac Gym 场景命令在 `SCENARIOS.md`。

典型的研究闭环是：

```text
新算法或配置
  → 小规模训练
  → 容量验证
  → 三种子正式训练
  → 六场景无窗口量化评测
  → Viewer 人工检查失败模式
  → 导出与固定样本复验
  → ROS/Gazebo 运动、地形和巡检回归
  → 安全与四场景正式验收
  → 更新 release/production.yaml
```

## 4. 输出边界

- 开发训练、catkin build/devel、ROS/Gazebo 日志、缓存和临时报告写入工作区顶层 `tmp/`。
- 正式、可追溯、通过独立审计的批次才写入 `runs/P01/`。
- 小型固定输入可版本化到 `experiments/fixed_samples/`。
- `release/production.yaml` 是实验结果进入生产链的唯一发布关口。

当前门槛、批次结论和场景重建后的复验要求见 `ACCEPTANCE.md`。
