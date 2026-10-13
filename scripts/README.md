# 实验脚本

这里保存可重复运行的 P01 实验编排脚本。命名固定为
`p01_e<阶段>_<动作>_<对象>.<扩展名>`，避免使用含义不明的 `run_*`、`test_*`
或 `audit_*` 文件名。

## 已迁入脚本

| 新名称 | 来源 | 作用 | 是否启动 GPU 任务 |
|---|---|---|---|
| `experiments/p01_e04_monitor_training_temperature.sh` | `tmp/e04-thermal-guard.sh` | 监控 E04 训练子进程，达到高温阈值时暂停、降温后恢复 | 否，只监控既有任务 |
| `experiments/p01_e06_train_reward_ablations.sh` | `tmp/run_e06_training.sh` | 批量执行 3 个奖励变体、3 个训练种子，采集日志、资源和检查点证据 | 是，最多顺序执行 9 次训练 |
| `experiments/p01_e06_evaluate_reward_ablations.sh` | `tmp/run_e06_evaluation.sh` | 对有效 E06 检查点运行 E05 的 6 场景冻结评测协议 | 是，最多顺序执行 54 次评测 |
| `experiments/p01_e06_audit_reward_ablations.py` | `tmp/audit_e06.py` | 只读审计报告、1080 条回合记录、失败轨迹、日志与资源上限 | 否 |

`_p01_experiment_common.sh` 是前三个 Shell 入口共享的内部函数库，不应单独执行。
它替代了原脚本对个人 `.codex` 目录中监控工具的依赖。

## E06 使用顺序

先激活固定的 `robotics_rl` Python 3.8 环境，然后从仓库根目录执行：

```bash
scripts/experiments/p01_e06_train_reward_ablations.sh --dry-run
BATCH_ID=20261012 PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python \
  scripts/experiments/p01_e06_train_reward_ablations.sh

BATCH_ID=20261012 PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python \
  scripts/experiments/p01_e06_evaluate_reward_ablations.sh

make ablation-report BATCH_ID=20261012 \
  RUNS_ROOT=runs/P01/e06_ablations \
  BASELINE=runs/P01/ppo_base/e05-summary.json \
  OUTPUT_JSON=runs/P01/e06_ablations/e06-summary.json \
  OUTPUT_MD=runs/P01/e06_ablations/e06-summary.md

scripts/experiments/p01_e06_audit_reward_ablations.py --batch-id 20261012
# 等价入口：make e06-audit BATCH_ID=20261012 REPORT=<REPORT_JSON>
```

训练和评测入口可重复调用：完整成功的任务会跳过，失败 attempt 会保留；脚本拒绝覆盖
不完整评测目录。`BATCH_ID` 默认是当天的 `YYYYMMDD`，复核历史 E06 数据时必须显式使用
`20261012`。可用 `VARIANTS`、`SEEDS` 或 `SCENARIOS` 环境变量限制诊断范围；正式结果必须
使用默认完整矩阵。

## 路径和温控

- 项目路径由脚本自身位置推导，不再写死用户主目录。
- E06 训练在启动前核对 `legged_gym` 固定提交和 `rsl_rl` 的 `v1.0.2` 提交，版本漂移时立即停止。
- `WORKSPACE_TMP` 默认指向工作区顶层的 `tmp/`，Torch 扩展、Matplotlib 和 Python 缓存均写入其中。
- `RUNS_ROOT` 默认是 `runs/P01/e06_ablations`；实验日志、检查点和证据仍放在这里，不提交大型产物。
- 默认在 65°C 以下启动任务，82°C 暂停、70°C 恢复。可以通过
  `GPU_COOLDOWN_C`、`GPU_PAUSE_C`、`GPU_RESUME_C` 调整，但正式实验不得静默改变。
- 两个 GPU 入口都支持 `--dry-run`；它只打印解析后的计划，不创建文件或启动任务。

## E04 温控守护

E04 脚本只用于已经启动的基线训练包装进程：

```bash
scripts/experiments/p01_e04_monitor_training_temperature.sh \
  <MAKE_PID> 0 e04_s0 tmp/e04-temperature-events.csv
```

该脚本会向指定 CSV 写入暂停、降温和恢复事件；退出时会尽力恢复被暂停的 Python 子进程。
