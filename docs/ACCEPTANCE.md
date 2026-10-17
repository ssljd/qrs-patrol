# 验收与发布说明

## 当前发布

当前生产选择由 `release/production.yaml` 记录。它固定策略、manifest、actuator 以及运动、
地形和巡检的正式证据来源。生产启动前会把该清单计入配置指纹；系统安全与总体验收批次
记录在本文，避免验收结果反向改变被验收配置的指纹。

最终系统安全正式批次：

- 批次：`runs/P01/e16_fault_recovery/20261017-r2/`
- 提交：`34e8e5d`；配置指纹：`bfc06e090330dc5756510f52ae05e2ad8d5fa7044a28a9c6f0cd8e0e9730dc4d`。
- 结果：8 类故障、59/59 项检查全部通过，失败检查为 0。
- 覆盖：传感器中断、消息延迟、数据冻结、定位跳变、道路封堵、动作延迟、外力推动、
  推理停止。
- 语义：严重故障锁存 `SAFE_STOP`，问题清除后显式、有限次数恢复；道路封堵保持
  `DEGRADED` 语义，命令 guard 延迟仍触发 `SAFE_STOP`。

该批次是在 E17 统一场景配置提交后重新生成的证据。任何后续影响组合指纹的修改仍需使用
新的干净提交重跑 E16；系统级验收批次记录在本文，避免把自身证据路径写入被哈希配置而
形成循环引用。

## 发布门槛

新算法进入 `release/production.yaml` 前至少满足：

1. 单元测试和生产目录边界全部通过。
2. 策略/地图/配置有不可混淆的批次证据和哈希。
3. 运动、地形与完整巡检审计无失败项。
4. 八类故障恢复重新通过，资源指标齐全。
5. `make system-dry-run HEADLESS=1` 和 ROS launch 展开成功。
6. GUI 运行由人工确认模型、步态、地图、规划和状态显示正常。
7. 四个工业场景覆盖 C0～C4，M0 每场景至少 10 回合且不少于 3 个种子。

## E17 总体验收协议

当前功能状态：四场景统一启动、真实扰动采集、M0/M1 计划、连续运行探针、严格结果组装和
独立审计器已实现。当前正式
状态：尚无新的 40 回合 E17 `passed` 批次，因此不能宣称 E17 M0 已验收。

`configs/runtime/benchmark.yaml` 是唯一门槛来源。M0 总计 40 回合，每场景的
10 回合分布到 C0～C4 和至少 3 个种子。每回合 JSON 必须包含：

- `scene`、`condition`、`profile`、`applied_perturbations`、`perturbation_evidence`、
  `seed`、`episode`；其中实际施加的扰动
  必须覆盖该条件在 `benchmark.yaml` 声明的全部要求，不能仅修改条件标签。
- `locomotion_success`、`fell`、`route_completed`、`checkpoint_errors_m`。
- `collision`、`minimum_clearance_m`、`replanning_latencies_seconds`。
- 四类异常的 `anomaly_counts.{class}.{tp,fp,fn}`。
- `inference_frequency_hz`、`real_time_factor`、`cpu_percent`、`memory_percent`、`gpu_percent`。
- `fault_expected`、`fault_detected`、`fault_response_seconds`、`fault_recovered`。

campaign 根还要记录 `continuous_run_seconds` 和 `unhandled_exceptions`。审计器拒绝重复回合
身份、计划外回合、缺少 `observed: true` 的扰动证据，并独立重算成功率、跌倒率、路线
完成率、碰撞率、重规划延迟、Macro-F1、
资源、故障恢复与连续运行门槛。

`fell` 沿用冻结 E05 定义：机体高度低于 0.30 m **且** 倾角超过 45°，两者同时连续
至少 0.20 秒。正常步态的短时下蹲不能单独记为跌倒。

E17 只有在新的正式目录同时包含 40 条真实回合记录、至少 20 分钟连续运行记录且独立审计
为 `passed` 后才算完成。四场景启动冒烟、单元测试或人工可视化都不能替代这项结论。

## 快速验收

```bash
make test
make system-dry-run HEADLESS=1
make visualize SCENARIO=locomotion
make visualize SCENARIO=integrated_patrol
make system
```

快速验收用于交付检查，不会生成新的正式结论。正式结论必须使用 `scripts/experiments/`
中的冻结入口并写入新的 `runs/P01/<实验>/<批次>/evidence/`。
