# 配置目录

- `runtime/`：生产系统唯一使用的功能化配置，包含统一场景注册和总体验收协议。
- `experiments/`：E01～E17 的冻结历史协议，仅供复现、审计和回归。
- `visual_scenarios.yaml`：可扩展的 GUI 场景注册表，同时包含生产场景和明确隔离的历史回归场景。

生产组合从 `runtime/system.yaml` 开始，发布产物由 `../release/production.yaml` 选择。
参数归属和修改后的验证顺序见 `../docs/CONFIGURATION.md`。
