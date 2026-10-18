# 验收与发布说明

## 当前发布

当前生产选择由 `release/production.yaml` 记录。它固定策略、manifest、actuator 以及运动、
地形和巡检的正式证据来源。生产启动前会把该清单计入配置指纹；系统安全与总体验收批次
记录在本文，避免验收结果反向改变被验收配置的指纹。

最终系统安全正式批次：

- 批次：`runs/P01/e16_fault_recovery/20261018-r1/`
- 提交：`d876cb4`；配置指纹：`d756ecaf32d4939b00b0fd0c2c141f754fe2e4f550c921826acdf4a28cf17bd5`。
- 结果：8 类故障、59/59 项检查全部通过，失败检查为 0。
- 覆盖：传感器中断、消息延迟、数据冻结、定位跳变、道路封堵、动作延迟、外力推动、
  推理停止。
- 语义：严重故障锁存 `SAFE_STOP`，问题清除后显式、有限次数恢复；道路封堵保持
  `DEGRADED` 语义，命令 guard 延迟仍触发 `SAFE_STOP`。

该批次是在 E17 运行稳定性修复后重新生成的证据，并取代 `20261017-r2` 作为当前结论。
任何后续影响组合指纹的修改仍需使用
新的干净提交重跑 E16；系统级验收批次记录在本文，避免把自身证据路径写入被哈希配置而
形成循环引用。

当前工业场景已经把每套 world/map/route 统一到
`scenes/industrial/<场景ID>/`，并进一步重建为四套不同的空间尺寸、碰撞布局、占据地图和
巡检路线。上面的 `20261018-r1` 是场景重建前最后一个完整正式基线，只证明当时的统一系统，
不能表述为当前四套几何已经通过正式验收。新结构发布前必须在干净提交上重跑 E16 和 E17；
场景启动与 dry-run 命令见[`SCENARIOS.md`](SCENARIOS.md)。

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
独立审计器已实现。M0 正式批次 `runs/P01/e17_four_scene/20261018-r1/` 已通过独立审计，
因此 E17 M0 已验收。

- 40 个隔离回合完整，四场景各 10 回合；运动和路线成功率均为 95%。
- 跌倒率 2.5%，碰撞率 0；最大检查点到达误差 0.24996 m。
- 异常检测 Macro-F1 为 1.0；故障检测率和恢复率均为 100%，最大故障响应 0.9842 s。
- 最小推理频率 50 Hz，最小实时因子 0.9666；连续运行 1,200.009 s，未处理异常为 0。
- 制造车间和仓储园区均为 10/10 成功；变电站传感器中断回合路线超时，地下通道 GPU
  负载回合在完成 3 个检查点后跌倒。两项失败均保留在 campaign 中，未被删除或改写。

批次最初基于 `d876cb4`，配置指纹为
`d756ecaf32d4939b00b0fd0c2c141f754fe2e4f550c921826acdf4a28cf17bd5`。续跑历史记录了
`fc6a723`：该提交只修复评测探针对“未及时观察到恢复”的失败留存和续跑时 Catkin 增量
重建，不改变冻结的生产配置、场景或回合计划。完整记录见 `evidence/resume-history.txt`。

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
make system
```

以上命令只检查仓库、统一启动链和默认完整系统。人工逐场景检查顺序及全部可视化命令见
[`SCENARIOS.md`](SCENARIOS.md)，不在本验收文档重复维护。快速验收不会生成新的正式结论；
正式结论必须使用 `scripts/experiments/` 中的冻结入口并写入新的
`runs/P01/<实验>/<批次>/evidence/`。
