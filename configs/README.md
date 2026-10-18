# 配置目录

- `runtime/`：生产系统唯一使用的功能化配置，包含统一场景注册和总体验收协议。
- `experiments/`：E01～E17 的冻结历史协议，仅供复现、审计和回归。
- `visual_scenarios.yaml`：可扩展的 Gazebo/RViz 功能场景注册表，包含组件演示和明确隔离的历史回归场景。

4个工业场景、12个Gazebo/RViz功能场景、6个Isaac Gym场景以及验收子场景的说明和启动
命令统一维护在 `../docs/SCENARIOS.md`。强化学习场景参数由
`../src/qrs_patrol/training/evaluation.py` 拥有，不在YAML中复制。

生产组合从 `runtime/system.yaml` 开始，发布产物由 `../release/production.yaml` 选择。
参数归属和修改后的验证顺序见 `../docs/CONFIGURATION.md`。
