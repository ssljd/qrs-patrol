# 配置目录

- `runtime/`：生产系统唯一使用的功能化配置，包含统一场景注册和总体验收协议。
- `experiments/`：冻结的历史研究、审计和回归协议，不参与生产启动。
- `visual_scenarios.yaml`：可扩展的 Gazebo/RViz 功能场景注册表，包含组件演示和明确隔离的历史回归场景。

4个工业场景、12个Gazebo/RViz功能场景、6个Isaac Gym场景以及验收子场景的说明和启动
命令统一维护在 `../docs/SCENARIOS.md`。强化学习场景参数由
`../src/qrs_patrol/training/evaluation.py` 拥有，不在YAML中复制。

`algorithms/` 是强化学习训练后端注册表。每个 YAML 只声明算法、策略网络、Runner、运行接口和
必要的超参数覆盖；机器人、奖励和地形仍由共享 `legged_gym` 任务拥有。配置文件名就是统一
命令的 `ALGORITHM` 参数值。`ppo`、`a2c`和`ppo_lstm`使用on-policy适配器；`sac`使用独立
off-policy Runner和CPU经验回放。这里只登记已经实现并通过检查点加载测试的算法。

生产组合从 `runtime/system.yaml` 开始，发布产物由 `../release/production.yaml` 选择。
参数归属和修改后的验证顺序见 `../docs/CONFIGURATION.md`。
