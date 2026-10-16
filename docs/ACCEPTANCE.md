# 验收与发布说明

## 当前发布

当前生产选择由 `release/production.yaml` 记录。它固定策略、manifest、actuator 以及运动、
地形、巡检和系统安全的正式证据来源。生产启动前会把该清单计入配置指纹。

最终系统安全正式批次：

- 批次：`runs/P01/e16_fault_recovery/20261016-r3/`
- 提交：`c8e1f3c`；配置指纹：`ae4df09002652ee428e95fdbfe852682dabac6d3d931c24c4d963df807724d10`。
- 结果：8 类故障、59/59 项检查全部通过，失败检查为 0。
- 覆盖：传感器中断、消息延迟、数据冻结、定位跳变、道路封堵、动作延迟、外力推动、
  推理停止。
- 语义：严重故障锁存 `SAFE_STOP`，问题清除后显式、有限次数恢复。

## 发布门槛

新算法进入 `release/production.yaml` 前至少满足：

1. 单元测试和生产目录边界全部通过。
2. 策略/地图/配置有不可混淆的批次证据和哈希。
3. 运动、地形与完整巡检审计无失败项。
4. 八类故障恢复重新通过，资源指标齐全。
5. `make system-dry-run HEADLESS=1` 和 ROS launch 展开成功。
6. GUI 运行由人工确认模型、步态、地图、规划和状态显示正常。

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
