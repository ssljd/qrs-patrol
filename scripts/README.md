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
| `experiments/p01_e07_train_robustness_stages.sh` | E07 新增 | 顺序执行 DR0～DR3、每阶段 3 个种子的正式鲁棒训练 | 是，最多顺序执行 12 次训练 |
| `experiments/p01_e07_evaluate_robustness_stages.sh` | E07 新增 | 对 12 个检查点运行 E05 的 6 场景冻结评测协议 | 是，最多顺序执行 72 次评测 |
| `experiments/p01_e08_export_and_verify_policy.sh` | E08 新增 | 导出代表性 DR2 策略、保存接口和固定样本，并在无训练栈进程中复验数值与 batch-1 延迟 | 是，仅观测采集使用 Isaac Gym GPU |
| `experiments/p01_e09_validate_ros_gazebo.sh` | E09 新增 | 隔离编译 catkin 工作区，启动最小四足场景并验收 ROS 时间、控制器、传感器、稳定性和实时率 | 否，启动 Gazebo server；`--debug` 只写 `tmp/` |
| `experiments/p01_e10_validate_tf_sensors.sh` | E10 新增 | 验收 TF 单根无环、传感器频率/方向/时间戳，LZ4 录包后在独立 ROS master 中真实回放复验 | 否，启动 Gazebo server；`--debug` 只写 `tmp/` |
| `experiments/p01_e11_validate_navigation.sh` | E11 新增 | 使用明确标注的带噪仿真里程计完成 GMapping、地图保存、AMCL、四类轨迹和重定位 M0 验收 | 否，顺序启动两次 Gazebo server；`--debug` 只写 `tmp/` |
| `experiments/p01_e12_validate_patrol_mission.sh` | E12 新增 | 执行四检查点固定路线，验收暂停/继续，并重启 ROS 后从持久化检查点恢复 | 否，顺序启动两次 Gazebo server；`--debug` 只写 `tmp/` |
| `experiments/p01_e13_validate_obstacle_avoidance.sh` | E13 新增 | 使用 move_base/DWA 重复执行五类障碍场景，验收完成率、碰撞、重规划延迟与封堵停车 | 否，启动 Gazebo server；`--debug` 只写 `tmp/` |
| `experiments/p01_e14_validate_anomaly_detection.sh` | E14 新增 | 采集五类受控视觉数据，运行轻量基线并审计数据隔离、逐类指标和 Macro-F1 | 否，启动 Gazebo server；`--debug` 只写 `tmp/` |
| `experiments/p01_e15_validate_policy_integration.sh` | E15 新增 | 独立回放冻结策略并在六个全新 Gazebo 实例中验收悬空、站立和四向低速运动 | 否，启动 Gazebo server；`--debug` 只写 `tmp/` |
| `experiments/p01_e15_validate_terrain.sh` | E15 M1 新增 | 在全新实例中审计 5° 坡道、三阶低台阶首阶和 μ=0.7 地面，不把真值反馈给策略 | 否，顺序启动三个 Gazebo server；`--debug` 只写 `tmp/` |
| `experiments/p01_e15_validate_patrol.sh` | E15 M2 新增 | 验收 move_base/DWA、AMCL、腿式里程计、PPO 和四检查点任务的完整闭环 | 否，启动一个 Gazebo server；`--debug` 只写 `tmp/` |
| `experiments/p01_e16_validate_fault_recovery.sh` | E16 新增 | 在八个隔离实例中验收监控、分级响应、safe-stop、有限恢复和资源指标 | 否，顺序启动八个 Gazebo server；`--debug` 只写 `tmp/` |
| `experiments/p01_e17_validate_four_scenes.sh` | E17 新增 | 执行四场景 40 个隔离扰动回合、20 分钟连续巡检、严格组装与独立审计；`--resume` 严格校验冻结计划与已完成回合后续跑 | 是，仅 GPU profile 运行有界 CUDA 负载；调试与中断隔离产物写 `tmp/` |
| `experiments/p01_e17_compute_load.py` | E17 新增 | 生成限定时长、可让步的 CPU/CUDA 真实计算负载 | 是，仅 `--resource gpu`；拒绝覆盖结果 |
| `run_system.sh` | 最终系统入口 | 从唯一组合配置启动 ANYmal C、PPO、导航、巡检、异常检测和安全监督 | 否；运行产物只写工作区顶层 `tmp/system/` |
| `inject_fault.sh` | 系统手动验收 | 向显式启用注入的仿真发布一个白名单故障 | 否；普通系统启动会拒绝 |
| `visualize.sh` | 可视化入口 | 列出或启动模型、传感器、SLAM、定位、巡检、避障、异常检测和 PPO 运动 GUI 场景 | 是；运行产物只写工作区顶层 `tmp/visual-demo/` |

`_p01_experiment_common.sh` 是批量 Shell 入口共享的内部函数库，不应单独执行。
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

## E07 使用顺序

E07 的 DR0～DR3 是累积配置，而不是在同一检查点上继续训练：DR0 关闭随机化；DR1
加入摩擦、质量和质心偏移；DR2 再加入地形课程和外力推动；DR3 再加入观测噪声、
0～2 控制步延迟和 0.9～1.1 电机强度。四个阶段都从头训练三个种子，保持 48 维
观测接口，因此可直接使用冻结的 E05 评测器。

```bash
scripts/experiments/p01_e07_train_robustness_stages.sh --dry-run
make e07-train-batch BATCH_ID=20261013 \
  PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python

make e07-eval-batch BATCH_ID=20261013 \
  PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python

make robustness-report BATCH_ID=20261013 \
  RUNS_ROOT=runs/P01/e07_robustness \
  BASELINE=runs/P01/ppo_base/e05-summary.json \
  OUTPUT_JSON=runs/P01/e07_robustness/e07-summary.json \
  OUTPUT_MD=runs/P01/e07_robustness/e07-summary.md
```

训练脚本仅把 `training.status=0` 且恰有一个 `model_300.pt` 的目录视为成功；重新执行会
跳过成功项并为失败项建立 `_attemptN`，不会隐藏失败种子。评测脚本拒绝覆盖不完整的场景
目录。报告器要求 12 次训练来自同一项目提交，并审计 72 次评测、1440 个回合、失败轨迹、
正常条件成功率下降和压力条件逐阶段变化。可以用 `PHASES`、`SEEDS`、`SCENARIOS` 缩小
诊断范围，但正式报告只接受完整矩阵。

## E08 使用顺序

E08 不按最好单种子挑选检查点。它冻结 E07 DR2 三种子的总体成功率，选择中位数结果
seed 2 的最终 `model_300.pt`。采集固定使用 4 个环境、种子 42、64 个样本，且不执行训练
更新或加载优化器状态。

```bash
scripts/experiments/p01_e08_export_and_verify_policy.sh --dry-run
make e08-export BATCH_ID=20261013 \
  PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python
```

正式入口要求项目工作树干净，核对 `legged_gym` 固定提交与 `rsl_rl` v1.0.2，拒绝覆盖
已有输出。导出进程使用 Isaac Gym Preview 4 获取真实观测；随后启动只依赖 PyTorch 的
CPU 进程，重新加载模型与固定样本，检查 SHA-256、动作和关节目标误差、训练栈隔离以及
单线程 batch-1 延迟。M0 阈值为 50 Hz / P95 不高于 20 ms，另记录是否达到 M1 的
100 Hz 目标。

## E09 使用顺序

E09 正式批次最初使用仓库自带的 primitive 四足描述。当前默认 Gazebo 模型已升级为
固定 `legged_gym` 提交中的开源 ANYmal C：保留 ANYbotics BSD-3-Clause 许可证、45 个
网格和上游质量/惯性数据，并通过 QRS Xacro 包装层增加传感器、传动和稳定 TF 别名。
旧 primitive Xacro 继续作为无网格回退模型。两种模型的 12 个执行关节名和初始关节角均
与 E08 策略接口一致。正式入口会把 catkin build/devel、ROS 日志、Gazebo 日志和
生成 URDF 全部放在工作区顶层 `tmp/`，并将 rosdep、构建、节点、话题、仿真时间和运行
指标证据写入 `runs/P01/e09_gazebo/<BATCH_ID>/evidence/`。

```bash
scripts/experiments/p01_e09_validate_ros_gazebo.sh --dry-run
scripts/experiments/p01_e09_validate_ros_gazebo.sh --debug
make e09-preflight BATCH_ID=20261013
```

自动验收以无界面模式运行，同时开启 100 Hz IMU、10 Hz LiDAR 和 15 Hz 320×240 RGB-D。
经过 5 秒稳定等待后采样 10 秒，要求实时率不低于 0.8、ANYmal C 机体高度在 0.55～0.70 m、水平
漂移不高于 0.02 m、高度变化不高于 0.015 m、滚转和俯仰绝对值不高于 0.12 rad。
`--debug` 不要求干净工作树并在 `tmp/e09-debug.*` 保存失败证据；正式入口要求干净工作树
且拒绝覆盖已有批次。

## E10 使用顺序

E10 在 E09 模型前方 2 m 放置红色标定物，左右各放置不同颜色的辅助地标，从而同时检查
LiDAR 正前方量测、RGB-D 中心深度和相机光轴。自动入口统计关节、IMU、LiDAR、RGB、
深度、点云和参考路径频率，检查时间戳单调性与延迟趋势，并验证 TF 只有
`base_footprint` 一个根、无环、无重复父级、无跳变且 `/tf` 与 `/tf_static` 各只有一个
发布者。随后使用 LZ4 录制 14 秒 bag，关闭 Gazebo，在独立 ROS master 中完整回放并重复
同一组数据、方向、时间和 TF 检查。

```bash
scripts/experiments/p01_e10_validate_tf_sensors.sh --dry-run
scripts/experiments/p01_e10_validate_tf_sensors.sh --debug
make e10-validate BATCH_ID=20261013
```

实时可视化需要先加载 E10 的隔离 catkin 环境。以下命令从仓库根目录执行，运行日志仍放
在工作区顶层 `tmp/`。RViz 初始只开启机器人模型，其余显示项按 `02`～`07` 的顺序逐项
开启，避免多个显示同时开启掩盖坐标或方向问题。

```bash
source /opt/ros/noetic/setup.bash
source ../../tmp/e10-formal-20261013/catkin-devel/setup.bash
export ROS_HOME="$PWD/../../tmp/e10-manual/ros-home"
export ROS_LOG_DIR="$PWD/../../tmp/e10-manual/ros-log"
export GAZEBO_LOG_PATH="$PWD/../../tmp/e10-manual/gazebo-log"
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR" "$GAZEBO_LOG_PATH"
roslaunch qrs_patrol_bringup sensor_validation.launch gui:=true rviz:=true
```

正式 bag 回放时，先启动只加载机器人描述和 RViz 的回放 launch，再在另一终端执行
`rosbag play`。bag 已包含 `/clock`，不要再加 `--clock` 生成第二个时间发布源。

```bash
roslaunch qrs_patrol_bringup sensor_replay.launch
rosbag play runs/P01/e10_sensors/20261013/evidence/bags/sensor_check.bag
```

## E11 使用顺序

E11 首先完成 M0 导航验证。专用房间包含非对称墙体、立柱和货架；M0 适配器通过
`/gazebo/set_model_state` 执行平面运动，并使用固定种子、有界相关噪声生成
`odom → base_footprint`。仿真真值只发布到独立评测话题，禁止接入 GMapping、AMCL 或后续
规划器。正式入口先运行约 51 秒探索轨迹并保存地图，再重启 Gazebo 加载该地图，执行直线、
矩形、原路返回、闭环和 5 次受控初始偏差重定位。

```bash
scripts/experiments/p01_e11_validate_navigation.sh --dry-run
scripts/experiments/p01_e11_validate_navigation.sh --debug
make e11-validate BATCH_ID=20261013
```

手动可视化建图时，从仓库根目录加载正式 catkin 环境，并继续将 ROS/Gazebo 日志放到
顶层 `tmp/`：

```bash
source /opt/ros/noetic/setup.bash
source ../../tmp/e11-formal-20261013/catkin-devel/setup.bash
export ROS_HOME="$PWD/../../tmp/e11-manual/ros-home"
export ROS_LOG_DIR="$PWD/../../tmp/e11-manual/ros-log"
export GAZEBO_LOG_PATH="$PWD/../../tmp/e11-manual/gazebo-log"
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR" "$GAZEBO_LOG_PATH"
roslaunch qrs_patrol_navigation mapping.launch gui:=true rviz:=true
```

保存地图后可切换定位模式：

```bash
rosrun map_server map_saver -f ../../tmp/e11-manual/map
roslaunch qrs_patrol_navigation localization.launch \
  map_file:="$PWD/../../tmp/e11-manual/map.yaml" gui:=true rviz:=true
```

这条 M0 链只证明 SLAM、地图和定位流程。由于平面适配器绕过了腿部动力学，不能据此宣称
完成 M1 腿式状态估计或 E15 PPO-Gazebo 控制。M1 仍需使用 IMU、关节/接触或腿式里程计
及扫描匹配替代仿真真值来源。

## E12 使用顺序

E12 读取 `configs/experiments/e12_warehouse_route.yaml`，通过 AMCL 位姿闭环到达四个必需检查点，
逐点执行检查并记录目标/实际位姿、误差、耗时、重试和结果。状态机提供暂停、继续和从头
开始服务，并把路线哈希、当前索引和既有记录持久化；使用 `start_mode:=resume` 重启时会
拒绝路线漂移并从当前检查点继续。

自动验收会暂停/继续一次，在第一个检查点完成后关闭整套 ROS/Gazebo，再用同一进度文件
重新启动并完成剩余路线。正式运行复用指定 E11 批次的地图：

```bash
scripts/experiments/p01_e12_validate_patrol_mission.sh --dry-run
scripts/experiments/p01_e12_validate_patrol_mission.sh --debug
make e12-validate BATCH_ID=20261013 E11_BATCH_ID=20261013
```

手动可视化时，`progress_file`、事件日志、摘要及 ROS/Gazebo 日志均应放在顶层 `tmp/`：

```bash
source /opt/ros/noetic/setup.bash
source ../../tmp/e12-formal-20261013/catkin-devel/setup.bash
export PYTHONPATH="$PWD/src:${PYTHONPATH:-}"
roslaunch qrs_patrol_navigation kinematic_patrol.launch \
  map_file:="$PWD/runs/P01/e11_navigation/20261013/evidence/maps/e11_m0.yaml" \
  route:="$PWD/configs/experiments/e12_warehouse_route.yaml" \
  progress_file:="$PWD/../../tmp/e12-manual/progress.json" \
  event_log:="$PWD/../../tmp/e12-manual/events.jsonl" \
  summary_file:="$PWD/../../tmp/e12-manual/summary.json" \
  start_mode:=start gui:=true rviz:=true
```

E12 仍使用 E11 M0 运动适配器，证明的是任务编排、持久化与恢复，不是腿式动力学控制。
状态和服务契约见 `interfaces/mission.md`。

## E13 使用顺序

E13 在 E11 的 AMCL 与带噪 M0 里程计上增加 `move_base`、GlobalPlanner、DWA 以及 LiDAR
障碍/膨胀/清除层。冻结协议包含无障碍基线、单个静态障碍、窄通道、慢速横穿障碍和完全
封堵五种场景，每种重复两次。自动验收要求可通行场景完成率不低于 90%、碰撞回合占比
不高于 8%、局部重规划延迟不超过 1 秒，并要求完全封堵时安全停车。

```bash
scripts/experiments/p01_e13_validate_obstacle_avoidance.sh --dry-run
scripts/experiments/p01_e13_validate_obstacle_avoidance.sh --debug
make e13-validate BATCH_ID=20261014 E11_BATCH_ID=20261013
```

手动可视化时继续把 ROS/Gazebo 日志和结果放到工作区顶层 `tmp/`：

```bash
source /opt/ros/noetic/setup.bash
source ../../tmp/e13-formal-20261014/catkin-devel/setup.bash
export PYTHONPATH="$PWD/src:${PYTHONPATH:-}"
mkdir -p "$PWD/../../tmp/e13-manual"
roslaunch qrs_patrol_navigation obstacle_validation.launch \
  map_file:="$PWD/runs/P01/e11_navigation/20261013/evidence/maps/e11_m0.yaml" \
  protocol:="$PWD/configs/experiments/e13_obstacle_scenarios.yaml" \
  results_file:="$PWD/../../tmp/e13-manual/results.json" gui:=true rviz:=true
```

RViz 会显示地图、ANYmal C、LiDAR、AMCL 位姿、局部代价地图、全局路径和 DWA 局部路径。
E13 的真值只用于独立碰撞/路径评估，不进入规划器；该阶段仍不证明腿式动力学或 PPO 控制。

## E14 使用顺序

E14 将算法、ROS 适配器和实验验收分开。冻结协议在七个独立采集批次中组合距离、视角、
光照、遮挡和背景，整批分配到训练、验证或测试集，避免相邻帧跨集合。五类各在每批采集
3 帧，共 105 张；独立评估器在 30 张未见测试图像上计算逐类 P/R/F1、混淆矩阵和
Macro-F1，并输出误检/漏检 JSONL。

```bash
scripts/experiments/p01_e14_validate_anomaly_detection.sh --dry-run
scripts/experiments/p01_e14_validate_anomaly_detection.sh --debug
make e14-validate BATCH_ID=20261014
make visualize SCENARIO=anomaly
```

当前轻量算法是 HSV 规则基线，并用 5 帧窗口内至少 3 帧一致来确认事件。它位于
`src/qrs_patrol/perception/anomaly.py`，可替换为学习算法；ROS Topic、事件字段、数据集和验收器保持
稳定。彩色物体仅是可控仿真代理，不证明真实烟火、仪表或工业异常检测能力。接口字段和
替换边界见 `interfaces/anomaly_detection.md`。

## E15 使用顺序

E15 M0 把 E08 的 48→12 FP32 TorchScript 策略接入 Gazebo ANYmal C。正式入口先在独立
CPU 进程复验固定样本，再为悬空标定、零速站立、前进、后退、侧移和转向各启动一个全新
Gazebo 实例。策略节点只读取 IMU、关节、接触、TF、上一动作和限幅后的导航命令；真值
`/gazebo/model_states` 只允许独立探针读取。

```bash
scripts/experiments/p01_e15_validate_policy_integration.sh --dry-run
scripts/experiments/p01_e15_validate_policy_integration.sh --debug
scripts/experiments/p01_e15_validate_policy_integration.sh --debug-scenario reverse
make e15-validate BATCH_ID=20261016-r5
scripts/experiments/p01_e15_validate_terrain.sh --debug-scenario stairs
scripts/experiments/p01_e15_validate_terrain.sh --debug
make e15-terrain-validate BATCH_ID=20261016-r5 M0_BATCH_ID=20261016-r5
scripts/experiments/p01_e15_validate_patrol.sh --debug
make e15-patrol-validate BATCH_ID=20261016-r6 \
  M0_BATCH_ID=20261016-r5 TERRAIN_BATCH_ID=20261016-r5
make visualize SCENARIO=locomotion
make visualize SCENARIO=integrated_patrol
```

`--debug-scenario` 只用于定位单个场景，不生成整体验收结论；正式模式无法跳过场景。默认
低层执行器是 Gazebo 原生 1 kHz 位置控制器，Python PD 和 ANYdrive LSTM 只保留为对照。
速度/加速度限幅、输入超时、关节目标/步长/速度、倾角、估计高度及 safe-stop 均在 ROS
适配层。地形脚本要求 E15 M0 审计先通过，再为每个场景启动全新实例；足端/模型真值只
用于独立评估。巡检脚本进一步要求 M0 和地形审计均通过，并验证策略节点不订阅 Gazebo
真值。最终正式结果为 M0/terrain `20261016-r5` 和 patrol `20261016-r6`，三份审计均通过。
单场景 `--debug-scenario` 只用于诊断，不代表整体验收。

## E16 使用顺序

生产入口用 `configs/runtime/system.yaml` 统一选择已验收的策略、地图、路线、导航和异常检测
组件，并新增原始/受保护 Topic 边界、健康状态机和有限恢复。日常可视化不启用故障注入：

```bash
make system
make system HEADLESS=1
make system-dry-run HEADLESS=1
```

只在受控验收时显式启用注入，并从另一个终端发布白名单故障：

```bash
make system ALLOW_FAULT_INJECTION=1
make fault FAULT=sensor_interruption
```

完整验证命令为：

```bash
scripts/experiments/p01_e16_validate_fault_recovery.sh --dry-run
scripts/experiments/p01_e16_validate_fault_recovery.sh --debug-fault external_push
scripts/experiments/p01_e16_validate_fault_recovery.sh --debug
make e16-validate BATCH_ID=<新批次> \
  M0_BATCH_ID=20261016-r5 \
  TERRAIN_BATCH_ID=20261016-r5 \
  PATROL_BATCH_ID=20261016-r6
```

正式模式要求工作树干净、三个 E15 前置审计均通过，并拒绝覆盖已有批次。八种故障各使用
全新的 ROS master 和 Gazebo；`SAFE_STOP` 必须显式恢复，`WARNING`/`DEGRADED` 在稳定窗口
后自动恢复。当前生产化收敛批次 `20261018-r1` 的 8/8 场景、资源指标和 59/59 项独立审计
检查全部通过。

## E17 使用顺序

先查看冻结的 M0 四场景 40 回合计划，再执行正式批次：

```bash
make e17-plan TIER=M0 OUTPUT=../../tmp/e17-m0-plan.json
make e17-validate BATCH_ID=<新批次>
```

正式入口为每个回合启动独立 ROS master/Gazebo，执行 40 个 C0～C4 扰动回合，再运行
至少 1,200 秒连续巡检并独立审计。当前通过的 M0 批次是 `20261018-r1`；原始回合、连续
运行结果和审计位于 `runs/P01/e17_four_scene/20261018-r1/evidence/`。

单回合和短连续运行只用于诊断，输出进入工作区顶层 `tmp/`：

```bash
scripts/experiments/p01_e17_validate_four_scenes.sh \
  --debug-episode warehouse_park sensor_interruption
scripts/experiments/p01_e17_validate_four_scenes.sh --debug-continuous 60
```

正式运行中断后，应先确认原 ROS/Gazebo 进程已退出，再从干净工作树续跑：

```bash
BATCH_ID=<原批次> scripts/experiments/p01_e17_validate_four_scenes.sh --resume
```

续跑会增量重建隔离 Catkin 工作区、比对冻结配置和计划、跳过严格校验通过的回合，并把
未完成目录移入 `WORKSPACE_TMP/e17-formal-<BATCH_ID>/resume-quarantine/`。不得手工补写
结果或状态文件。`make e17-plan TIER=M1` 可以生成四场景 120 回合、5 种子的计划，但当前
正式运行器和通过结论均限定为 M0，尚不能把计划生成表述为 M1 已验收。

## 路径和温控

所有场景的分类、说明和逐项可视化命令见 `docs/SCENARIOS.md`。ROS/Gazebo入口使用
`make visualize SCENARIO=...`，Isaac Gym Preview 4入口使用
`make rl-visualize SCENARIO=...`；二者均把缓存写入工作区顶层 `tmp/`。

- 项目路径由脚本自身位置推导，不再写死用户主目录。
- E06/E07 训练在启动前核对 `legged_gym` 固定提交和 `rsl_rl` 的 `v1.0.2` 提交，版本漂移时立即停止。
- `WORKSPACE_TMP` 默认指向工作区顶层的 `tmp/`，Torch 扩展、Matplotlib 和 Python 缓存均写入其中。
- E09 的 catkin build/devel、ROS/Gazebo 日志和生成 URDF 也全部写入 `WORKSPACE_TMP`，不在仓库 `ros_ws/` 生成 build/devel。
- E10 的 catkin build/devel、ROS/Gazebo 日志和 Python 缓存也写入 `WORKSPACE_TMP`；正式 bag、TF 图和验收 JSON 属于阶段证据，写入 `runs/P01/e10_sensors/`。
- E11 的隔离 catkin、ROS/Gazebo 日志和调试地图写入 `WORKSPACE_TMP`；正式地图、TF 图、轨迹误差和重定位结果写入 `runs/P01/e11_navigation/`。
- E12 的隔离 catkin、ROS/Gazebo 日志和模型展开文件写入 `WORKSPACE_TMP`；正式路线、任务状态、事件、逐点记录和审计写入 `runs/P01/e12_patrol/`。
- E13 的隔离 catkin、ROS/Gazebo 日志和 Python 缓存写入 `WORKSPACE_TMP`；正式规划器配置、逐回合避障指标和审计写入 `runs/P01/e13_obstacle_avoidance/`。
- E14 的隔离 catkin、ROS/Gazebo 日志和 Python 缓存写入 `WORKSPACE_TMP`；正式数据集、预测、事件、错误库和审计写入 `runs/P01/e14_anomaly_detection/`。
- E15 的隔离 catkin、六组 ROS/Gazebo 日志和 Python 缓存写入 `WORKSPACE_TMP`；正式离线回放、逐场景指标和独立审计写入 `runs/P01/e15_policy_integration/`。
- E15 M1 地形的隔离 catkin、三个 ROS/Gazebo 实例和缓存写入 `WORKSPACE_TMP`；正式场景 JSON 与审计写入 `runs/P01/e15_terrain/`。
- E15 M2 巡检的隔离 catkin、ROS/Gazebo 日志和缓存写入 `WORKSPACE_TMP`；正式任务状态、探针和审计写入 `runs/P01/e15_patrol/`。
- E16 的隔离 catkin、八组 ROS/Gazebo 日志和缓存写入 `WORKSPACE_TMP/e16-formal-<BATCH_ID>/`；正式逐故障结果和审计写入 `runs/P01/e16_fault_recovery/`。
- E17 的隔离 catkin、逐回合 ROS/Gazebo 日志、续跑隔离目录和缓存写入 `WORKSPACE_TMP/e17-formal-<BATCH_ID>/`；正式 40 回合、连续运行和独立审计写入 `runs/P01/e17_four_scene/`。
- `RUNS_ROOT` 默认按阶段使用 `runs/P01/e06_ablations` 或 `runs/P01/e07_robustness`；实验日志、检查点和证据仍放在这里，不提交大型产物。
- 默认在 65°C 以下启动任务，82°C 暂停、70°C 恢复。可以通过
  `GPU_COOLDOWN_C`、`GPU_PAUSE_C`、`GPU_RESUME_C` 调整，但正式实验不得静默改变。
- E06/E07/E08 的五个批量 GPU 入口都支持 `--dry-run`；它只打印解析后的计划，不创建文件或启动任务。

## E04 温控守护

E04 脚本只用于已经启动的基线训练包装进程：

```bash
scripts/experiments/p01_e04_monitor_training_temperature.sh \
  <MAKE_PID> 0 e04_s0 tmp/e04-temperature-events.csv
```

该脚本会向指定 CSV 写入暂停、降温和恢复事件；退出时会尽力恢复被暂停的 Python 子进程。
