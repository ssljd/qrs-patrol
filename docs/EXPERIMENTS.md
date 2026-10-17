# 历史实验说明

E01～E17 是项目形成过程中的可复现实验编号，不是当前生产架构。为了保留科学复现和验收
追溯，阶段名称仍存在于以下明确隔离的位置：

- `configs/experiments/`：冻结实验协议。
- `scripts/experiments/`：批次编排与审计入口。
- ROS 包内各 `experiments/`：历史 launch、世界、RViz、探针和配置。
- `experiments/fixed_samples/`：冻结样本。
- `tests/`：阶段契约回归。
- `runs/P01/`：正式原始证据与审计结果。

这些文件不会由 `make system` 直接选择。生产系统只通过中性的组合根和发布清单引用已经
验收的策略与地图证据。

实验入口仍保留在 Makefile，例如：

```bash
make e15-validate BATCH_ID=<新批次>
make e15-terrain-validate BATCH_ID=<新批次> M0_BATCH_ID=<运动批次>
make e15-patrol-validate BATCH_ID=<新批次> M0_BATCH_ID=<运动批次> \
  TERRAIN_BATCH_ID=<地形批次>
make e16-validate BATCH_ID=<新批次> M0_BATCH_ID=<运动批次> \
  TERRAIN_BATCH_ID=<地形批次> PATROL_BATCH_ID=<巡检批次>
make e17-plan TIER=M0 OUTPUT=../../tmp/e17-m0-plan.json
make e17-validate BATCH_ID=<新批次>
make e17-audit RESULTS=<原始回合结果> OUTPUT=../../tmp/e17-audit.json
```

正式实验要求干净工作树且拒绝覆盖已有批次；调试使用脚本的 `--debug` 或 `--dry-run`，
中间产物写入工作区顶层 `tmp/`。各阶段的完整参数、预算和历史结果见仓库 README 与
`scripts/README.md`。

当优化算法时，不要修改既有 `runs/` 伪装成新结果。应创建新批次、保存新审计，再更新
`release/production.yaml`。该清单是“实验结果何时进入生产”的唯一发布关口。
