# qrs-patrol

P01 四足巡检独立仓库，覆盖 Isaac Gym 运动训练、Gazebo/ROS1 巡检和仿真到仿真策略接入。

## 当前状态

`E01 preflight ready`：仓库契约、六类项目入口和可重复的 E01 环境预检已经建立；运动、导航、异常检测和完整系统尚未实现。`smoke` 只验证仓库结构，E01 是否通过以对应运行目录中的 `environment.json` 为准。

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
make train
make eval
make system
make fault
make report
make test
```

`preflight` 采集 P01 E01 的环境、Git、GPU、配置和入口证据；`train`、`eval`、`system`、`fault`、`report` 仍返回 `scaffold`。

## 目录

- `configs/`：PPO、Gazebo、路线和接口配置。
- `interfaces/`：观测、动作、ROS Topic/TF 契约。
- `fixed_samples/`：离线接口回归样本。
- `ros_ws/`：P01 独立 catkin 工作区。
- `runs/`、`reports/`：本地实验与报告，不提交大型产物。
- `release/`：`p01-locomotion-patrol` 版本化交付包。
