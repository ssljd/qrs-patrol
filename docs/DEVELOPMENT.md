# 算法开发与替换指南

## 开发原则

算法逻辑写入对应的领域包：运动放在 `locomotion/`，定位和巡检放在 `navigation/`，
计算机视觉放在 `perception/`，训练流程放在 `training/`。ROS 节点只负责消息转换、参数读取、
发布和服务。这样可以用普通单元测试验证算法，而不必每次启动 Gazebo。

不要创建新的顶层通用 `algorithms/` 目录，也不要把所有算法重新平铺到 `src/qrs_patrol/` 根目录。
根目录只保留包元数据和统一 CLI；四场景评测、生产启动和显示编排分别归
`benchmarking/`、`system/` 和 `visualization/`。

不要新增 `e17_*` 一类生产文件。新算法以功能名命名，并通过现有生产配置选择；一次性
对比、消融和验收脚本放入 `experiments/`。

## 替换运动策略

1. 保持 48 维观测、12 维动作、关节顺序和 50 Hz 契约，或先版本化接口。
2. 导出 `policy.pt` 和 manifest，执行独立进程数值/延迟复验。
3. 更新 `configs/runtime/locomotion.yaml` 中与新策略匹配的哈希和限制。
4. 在 `release/production.yaml` 选择新产物。
5. 依次运行运动、地形、完整巡检和故障恢复验收。
6. 在四个生产场景重跑总体验收，不得只使用仓储默认场景。

关键运行适配位于 `qrs_patrol_control/scripts/locomotion_policy_node.py`；与 ROS 解耦的
命令限幅、观测构造和里程计位于 `src/qrs_patrol/locomotion/control.py`，策略接口位于
`locomotion/contract.py`，TorchScript 封装位于 `locomotion/policy.py`。不要把 Gazebo
`/model_states` 反馈给策略。

## 添加强化学习训练后端

训练方法必须通过 `src/qrs_patrol/training/backends/` 接入，不得为每种算法复制训练、评测
和Viewer脚本。实现顺序：

1. 在 `configs/algorithms/<算法名>.yaml` 声明 backend、Runner、算法类、策略类、运行接口和参数。
2. PPO类 on-policy 方法复用 `ppo.py:RslRlBackend`；若固定 `rsl_rl` 已提供算法类，把
   `provider` 设为 `rsl_rl`，否则用 `module:symbol` 注入算法类。
3. SAC、TD3等 off-policy 方法不能伪装成 `OnPolicyRunner`，应实现 `base.py` 定义的后端接口、
   独立 replay buffer、Runner、检查点加载和确定性推理策略。
4. 保持 `runner.py`、`evaluate.py` 和 `visualize.py` 共用 `registry.py` 创建 Runner。
5. 为配置校验、原配置不被修改、训练结果索引和Viewer检查点解析添加测试。
6. 更新本架构文档的目录和关键文件说明，并在使用手册记录参数和操作边界。

无状态 `48×12` 策略可以继续使用当前生产接口。循环策略、观测历史、教师—学生、AMP或
分层策略必须先扩展 `interfaces/locomotion.md`、导出器和ROS运行节点。配置中
`export_supported: false` 的算法只能训练和Isaac Gym可视化，不能写入生产发布清单。

用户侧命令保持不变，只切换 `ALGORITHM=<算法名>`。完整训练和可视化验证示例由
[使用手册](USER_MANUAL.md)维护；六种场景的含义只在[`SCENARIOS.md`](SCENARIOS.md)维护。

算法配置只在实现完成后加入。不要提前创建空的 `td3.yaml`、`rma.yaml`、`dreamwaq.yaml` 或
`amp.yaml`，因为配置文件本身就是可运行算法注册表，不是路线图。

## 替换定位或规划算法

保持 `map -> odom -> base_footprint` 的单一发布者关系和 `/p01/raw/cmd_vel_nav` 输出边界。
新定位器应输出与 AMCL 等价的位姿/协方差接口；新规划器应输出 `Twist` 并继续经过 I/O
guard。配置放在 `qrs_patrol_navigation/config/`，不要写进 system launch。

## 替换异常检测

核心算法位于 `src/qrs_patrol/perception/anomaly.py`，独立验收位于
`src/qrs_patrol/perception/validation.py`，ROS 适配位于
`qrs_patrol_perception`。可以替换 HSV 基线，但应保持类别映射、时间确认、事件 JSON 和
证据图像接口。真实数据算法不得把受控彩色代理的指标表述为真实场景泛化能力。

## 添加可视化功能

若已有 ROS launch，只需在 `configs/visual_scenarios.yaml` 声明：场景 ID、包、launch、
允许覆盖的参数和必需文件。验证：

```bash
make visualize-list
make visualize-dry-run SCENARIO=<场景ID>
make visualize SCENARIO=<场景ID>
```

只有需要新的运行编排行为时才修改 `src/qrs_patrol/visualization/launcher.py`。视觉识别算法
属于 `perception/`，不能放进 `visualization/`。

Isaac Gym场景不是ROS launch。新增强化学习场景时，应在
`src/qrs_patrol/training/evaluation.py` 同时增加场景参数和说明，让正式Evaluator与
`make rl-visualize` 共用同一实现，并更新[`SCENARIOS.md`](SCENARIOS.md)。禁止为Viewer
复制一套独立地形参数。

## 添加或修改完整场景

修改 `configs/runtime/scenes.yaml` 和
`qrs_patrol_bringup/scenes/industrial/<场景ID>/` 下对应的 `world.world`、`map.yaml`、
`map.pgm`、`patrol_route.yaml`，不要复制 `system.launch`。场景 ID 和 SDF 内部 world 名必须
一致。若地面或障碍物改变了可通行区，必须同步该场景的 map/route；若只是材质、照明或
不影响路线的背景物体，仍需保留场景目录内已有 map/route。修改后至少执行四个 scene
的 `make system-dry-run ... HEADLESS=1`、ROS 构建和四场景审计。

## 测试与构建

```bash
make test
make ros-build
make system-dry-run HEADLESS=1
```

生产文件名和 Python 领域目录边界由 `tests/test_production_layout.py` 自动检查。所有新临时产物必须进入工作区
顶层 `tmp/`；正式证据进入 `runs/`，源码目录不存放构建缓存。

## 提交建议

将代码/配置和文档/证据分开提交，便于审计。提交前检查 `git status --short`、完整测试、
launch 展开和生产 dry-run。不要提交 `tmp/`、ROS 日志、catkin build/devel 或 Python 缓存。
