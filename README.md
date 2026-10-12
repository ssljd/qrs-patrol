# qrs-patrol

P01 四足巡检独立仓库，覆盖 Isaac Gym 运动训练、Gazebo/ROS1 巡检和仿真到仿真策略接入。

## 当前状态

`E03 scale ready`：E01 环境预检和 E02 两次 64 环境冒烟已通过；Preview 4 容量阶梯固定为 512 → 1024 → 2048，前一级通过且显存余量安全后才能进入下一级。容量测试和短冒烟检查点只验证执行链路与本机承载能力，不代表策略收敛。导航、异常检测和完整系统尚未实现。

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
make viewer LOG_ROOT=<RUN_DIR>/evidence/training LOAD_RUN=<TRAINING_SUBDIR> CHECKPOINT=5
make eval
make system
make fault
make report
make test
```

`preflight` 采集 P01 E01 的环境、Git、GPU、配置和入口证据。`train` 固定执行 E02 的 64 环境、5 迭代无头训练；`scale` 只接受 512、1024 或 2048 环境并执行同样的 5 次迭代；两者都将 TensorBoard 文件和检查点直接写入 `LOG_ROOT`。`viewer` 从同一根目录加载检查点并打开一个机器人场景。`eval`、`system`、`fault`、`report` 仍为脚手架。

E02 要求种子 0、1 连续各成功一次。Viewer 默认运行 600 个仿真步；它证明图形窗口和检查点加载链路可用，不证明机器人已学会稳定行走。

E03 固定使用种子 0、无头模式和 5 次迭代，并在每一级保存 1 秒间隔的 GPU 显存、利用率和温度采样。除环境数量外不得改变任务、rollout、网络、优化器、地形或传感器配置；任一级失败或峰值显存余量低于 1024 MiB 时停止扩容。

## 目录

- `configs/`：PPO、Gazebo、路线和接口配置。
- `interfaces/`：观测、动作、ROS Topic/TF 契约。
- `fixed_samples/`：离线接口回归样本。
- `ros_ws/`：P01 独立 catkin 工作区。
- `runs/`、`reports/`：本地实验与报告，不提交大型产物。
- `release/`：`p01-locomotion-patrol` 版本化交付包。
