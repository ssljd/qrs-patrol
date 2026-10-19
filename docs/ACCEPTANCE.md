# 验收与发布说明

本文只记录正式门槛、证据和当前结论。日常启动看 `USER_MANUAL.md`，全部场景命令看
`SCENARIOS.md`，批量脚本用法看 `scripts/README.md`。

## 1. 当前发布结论

当前策略、manifest 和 actuator 由 `release/production.yaml` 选择。最近一次完整安全批次位于
`runs/P01/e16_fault_recovery/20261018-r1/`：提交 `d876cb4`，配置指纹
`d756ecaf32d4939b00b0fd0c2c141f754fe2e4f550c921826acdf4a28cf17bd5`，八类故障共
59/59 项检查通过。

最近一次四场景批次位于 `runs/P01/e17_four_scene/20261018-r1/`，独立审计记录：

- 四个场景各 10 回合，共 40 个隔离回合；运动和路线成功率均为 95%。
- 跌倒率 2.5%，碰撞率 0，最大检查点到达误差 0.24996 m。
- 异常检测 Macro-F1 为 1.0；故障检测率和恢复率均为 100%。
- 最小推理频率 50 Hz，最小实时因子 0.9666；连续运行 1,200.009 秒。
- 两个失败回合保留在原始 campaign 中，没有删除或改写。

重要限制：上述证据生成后，四个工业 world/map/route 已重建为不同空间尺寸、碰撞布局和
路线。因此这些批次证明的是重建前统一系统，不能作为当前四套几何的最终发布结论。正式
发布当前场景前，必须从干净提交重新执行安全验收与四场景验收。

## 2. 发布门槛

新算法或新场景进入生产发布前，至少满足：

1. 单元测试、配置约束和目录边界全部通过。
2. 策略、地图、路线和配置具有批次、提交、SHA-256 和配置指纹。
3. 运动、地形、完整巡检和故障恢复审计无失败项。
4. `make system-dry-run HEADLESS=1`、ROS 构建和 launch 展开成功。
5. 人工确认 Gazebo 模型、关节步态、地图、规划、传感器和状态显示正常。
6. 四个工业场景覆盖正常、地形/外力、障碍、传感器和计算压力条件。
7. 最低等级每场景至少 10 回合、总计 40 回合并覆盖不少于 3 个种子。
8. 连续运行不少于 20 分钟，未处理异常为 0，且独立审计为 `passed`。

## 3. 四场景证据协议

`configs/runtime/benchmark.yaml` 是门槛的唯一配置来源。每个回合 JSON 必须包含：

- 身份：`scene`、`condition`、`profile`、`seed`、`episode`。
- 扰动：`applied_perturbations`、`perturbation_evidence`，并证明实际观察到扰动。
- 运动：`locomotion_success`、`fell`、`route_completed`、`checkpoint_errors_m`。
- 避障：`collision`、`minimum_clearance_m`、`replanning_latencies_seconds`。
- 感知：四类异常的 `tp`、`fp`、`fn`。
- 性能：推理频率、实时因子、CPU、内存和 GPU 占用。
- 故障：是否预期、是否检测、响应时间和是否恢复。

campaign 根还必须记录 `continuous_run_seconds` 和 `unhandled_exceptions`。审计器拒绝重复身份、
计划外回合、缺失扰动证据或不完整资源字段，并独立重算所有比率和门槛。

跌倒定义为：机体相对高度低于 0.30 m，且倾角超过 45°，两者同时持续至少 0.20 秒。正常
步态短时下蹲不能单独记为跌倒。

## 4. 执行入口

先生成计划，再运行正式批次：

```bash
make benchmark-plan TIER=M0 OUTPUT=../../tmp/benchmark-plan.json
make benchmark-validate BATCH_ID=<新批次>
```

安全和四场景批次的完整前置参数见 `scripts/README.md`。正式脚本拒绝覆盖已有批次；中断后的
续跑必须使用脚本提供的 `--resume`，不得手工补回合或修改已有 JSON。

独立复核已有原始结果：

```bash
make benchmark-audit RESULTS=<原始结果目录> \
  OUTPUT=../../tmp/benchmark-audit.json
```

`make test`、dry-run 或人工可视化只能证明代码与显示链路，不能替代正式批次结论。

## 5. 快速人工检查

```bash
make test
make system-dry-run HEADLESS=1
make system
```

逐个工业场景和功能场景的可复制命令见 `SCENARIOS.md`。人工检查发现的异常应先修复并形成
新提交，再创建新批次；不得修改 `runs/` 中旧证据来表达新结论。
