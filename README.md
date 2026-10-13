# qrs-patrol

P01 四足巡检独立仓库，覆盖 Isaac Gym 运动训练、Gazebo/ROS1 巡检和仿真到仿真策略接入。

## 当前状态

`E07 implementation ready / debug and 2048-env scale passed / formal matrix pending`：E01～E06 的环境、训练、独立评测和单变量消融链已经贯通；E06 没有变体同时达到随机地形成功率 85% 和总体跌倒率 10% 的 M0 门槛。E07 已实现 DR0～DR3 累积鲁棒训练：依次加入物理参数随机化、地形课程与推动、观测噪声与执行器不确定性。四阶段 64 环境调试均通过，最重的 DR3 已通过 512/1024/2048 环境容量阶梯；2048 环境峰值采样显存 5639 MiB、最高温度 68°C。正式的 4 阶段 × 3 种子训练和 72 次冻结评测尚待完成。导航、异常检测和完整系统尚未实现。

## 固定环境

- Ubuntu 20.04、Python 3.8。
- Isaac Gym Preview 4、PyTorch 1.10.0+cu113。
- `legged_gym` 固定提交 `8fa29acc6fd1910c3d9659eef6310bdd301cde0a`。
- `rsl_rl` v1.0.2 与已记录的 TensorBoard 兼容补丁。
- ROS1 Noetic、Gazebo 11。

外部依赖通过环境变量或发布清单定位，不复制到本仓库，也不依赖 P02/P03 工作目录。

## 入口

```bash
make smoke
make preflight \
  OUTPUT=<RUN_DIR>/evidence \
  ISAAC_GYM_ROOT=<ISAAC_GYM_ROOT> \
  LEGGED_GYM_ROOT=<LEGGED_GYM_ROOT> \
  RSL_RL_ROOT=<RSL_RL_ROOT> \
  RECOVERY_ROOT=<OPTIONAL_RECOVERY_EVIDENCE>
make train LOG_ROOT=<RUN_DIR>/evidence/training SEED=0 RUN_NAME=e02_s0
make scale LOG_ROOT=<RUN_DIR>/evidence/training/env-512 NUM_ENVS=512 SEED=0
make baseline LOG_ROOT=<RUN_DIR>/evidence/training SEED=0 RUN_NAME=e04_s0
make ablation LOG_ROOT=<RUN_DIR>/evidence/training SEED=0 VARIANT=orientation_x2 RUN_NAME=e06_orientation_x2_s0
make robust-debug LOG_ROOT=<TMP_DIR>/training PHASE=dr3 SEED=0
make robust-scale LOG_ROOT=<TMP_DIR>/training PHASE=dr3 NUM_ENVS=2048 SEED=0
make robust LOG_ROOT=<RUN_DIR>/evidence/training PHASE=dr3 SEED=0 RUN_NAME=e07_dr3_s0
make metrics LOG=<RUN_DIR>/evidence/training.log OUTPUT=<RUN_DIR>/evidence/training-metrics.json
make eval-suite TRAINING_ROOT=<RUN_DIR>/evidence/training LOAD_RUN=<TRAINING_SUBDIR> OUTPUT_ROOT=<EVAL_DIR>
make ablation-report RUNS_ROOT=runs/P01/e06_ablations BASELINE=runs/P01/ppo_base/e05-summary.json OUTPUT_JSON=runs/P01/e06_ablations/e06-summary.json OUTPUT_MD=runs/P01/e06_ablations/e06-summary.md
make e06-train-batch BATCH_ID=20261012 PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python
make e06-eval-batch BATCH_ID=20261012 PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python
make e06-audit BATCH_ID=20261012 PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python
make e07-train-batch BATCH_ID=20261013 PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python
make e07-eval-batch BATCH_ID=20261013 PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python
make robustness-report BATCH_ID=20261013 RUNS_ROOT=runs/P01/e07_robustness BASELINE=runs/P01/ppo_base/e05-summary.json OUTPUT_JSON=runs/P01/e07_robustness/e07-summary.json OUTPUT_MD=runs/P01/e07_robustness/e07-summary.md
make viewer LOG_ROOT=<RUN_DIR>/evidence/training LOAD_RUN=<TRAINING_SUBDIR> CHECKPOINT=5
make system
make fault
make report
make test
```

`preflight` 采集 P01 E01 证据。`train` 固定执行 E02 的 64 环境短训练；`scale` 执行 E03 容量阶梯；`baseline` 只接受 E04 的三个种子并固定执行 2048 环境、300 迭代；`ablation` 同样冻结三个种子和训练预算，并只接受 E06 声明的单变量奖励变体；`robust-debug`、`robust-scale`、`robust` 分别执行 E07 调试、容量和正式预算。`metrics` 从完整控制台日志提取最终/最佳训练回报、FPS、timestep 和训练耗时。训练输出直接写入 `LOG_ROOT`。`eval-suite` 使用 E05 的独立评测器依次运行平地、坡道、台阶、随机地形、外力推动和低摩擦场景，不执行训练更新；`ablation-report` 和 `robustness-report` 分别审计 E06/E07 的训练状态、检查点、评估协议、回合数和失败轨迹；`viewer` 加载检查点并显示机器人。`system`、`fault`、`report` 仍为脚手架。

E02 要求种子 0、1 连续各成功一次。Viewer 默认运行 600 个仿真步；它证明图形窗口和检查点加载链路可用，不证明机器人已学会稳定行走。

E03 固定使用种子 0、无头模式和 5 次迭代，并在每一级保存 1 秒间隔的 GPU 显存、利用率和温度采样。除环境数量外不得改变任务、rollout、网络、优化器、地形或传感器配置；任一级失败或峰值显存余量低于 1024 MiB 时停止扩容。

E04 使用上游 `anymal_c_flat` 的 300 迭代默认值和每 50 轮保存规则，每个种子处理 14,745,600 timestep。E05 固定使用最终 `model_300.pt` 进行独立评测；不依据有噪声的训练回报挑选“最好”检查点。

E05 固定评测种子 42，每个场景并行运行 20 个首回合。达到 20 秒超时且未满足跌倒条件记为成功；机体相对高度低于 0.30 m、倾角超过 45 度且连续保持至少 0.20 秒记为跌倒。输出逐回合指标；失败回合额外保存终止前 50 步的状态、动作、力矩与接触力轨迹。

E04/E06/E07 的批量训练、评测、温控与结果审计脚本位于 `scripts/experiments/`，并采用 `p01_e<阶段>_<动作>_<对象>` 命名。脚本不写死工作区路径或依赖个人 `.codex` 工具目录；完整参数、执行顺序、续跑规则和温控阈值见 [`scripts/README.md`](scripts/README.md)。`tmp/` 只保留调试、容量测试等中间产物，不作为正式入口。

## 目录

- `configs/`：PPO、Gazebo、路线和接口配置。
- `interfaces/`：观测、动作、ROS Topic/TF 契约。
- `fixed_samples/`：离线接口回归样本。
- `scripts/`：版本化实验编排、资源监控和只读审计入口。
- `ros_ws/`：P01 独立 catkin 工作区。
- `runs/`、`reports/`：本地实验与报告，不提交大型产物。
- `release/`：`p01-locomotion-patrol` 版本化交付包。
