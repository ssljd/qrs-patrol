# qrs-patrol

P01 四足巡检独立仓库，覆盖 Isaac Gym 运动训练、Gazebo/ROS1 巡检和仿真到仿真策略接入。

## 当前状态

`E15 M1 terrain harness complete / slope and 1 cm first step pass / low friction blocked`：E01～E15 M0 的训练评测、策略导出、ROS/Gazebo、导航、巡检、避障、异常检测和 PPO 低速闭环已经贯通。E15 M1 已增加坡道、三阶低台阶和低摩擦的隔离 Gazebo 验证框架；5° 上坡和首个 1 cm 台阶通过，但 μ=0.7 地面发生反向滑移并触发高度保护，因此地形子阶段尚未整体验收。E07 的 DR2 总体成功率为 78.33%、总体跌倒率为 21.67%，运动质量 M0 本就未通过；后续必须优化策略/步态，不能通过降低验收标准掩盖。Gazebo 默认模型为固定上游提交的开源 ANYmal C。`move_base` 限速接入和完整 PPO 巡检路线尚未开始，最终统一交付仍需完成。

## 固定环境

- Ubuntu 20.04、Python 3.8。
- Isaac Gym Preview 4、PyTorch 1.10.0+cu113。
- `legged_gym` 固定提交 `8fa29acc6fd1910c3d9659eef6310bdd301cde0a`。
- `rsl_rl` v1.0.2 与已记录的 TensorBoard 兼容补丁。
- ROS1 Noetic、Gazebo 11。

外部依赖通过环境变量或发布清单定位，不复制到本仓库，也不依赖 P02/P03 工作目录。

## 入口

```bash
make smoke
make preflight \
  OUTPUT=<RUN_DIR>/evidence \
  ISAAC_GYM_ROOT=<ISAAC_GYM_ROOT> \
  LEGGED_GYM_ROOT=<LEGGED_GYM_ROOT> \
  RSL_RL_ROOT=<RSL_RL_ROOT> \
  RECOVERY_ROOT=<OPTIONAL_RECOVERY_EVIDENCE>
make train LOG_ROOT=<RUN_DIR>/evidence/training SEED=0 RUN_NAME=e02_s0
make scale LOG_ROOT=<RUN_DIR>/evidence/training/env-512 NUM_ENVS=512 SEED=0
make baseline LOG_ROOT=<RUN_DIR>/evidence/training SEED=0 RUN_NAME=e04_s0
make ablation LOG_ROOT=<RUN_DIR>/evidence/training SEED=0 VARIANT=orientation_x2 RUN_NAME=e06_orientation_x2_s0
make robust-debug LOG_ROOT=<TMP_DIR>/training PHASE=dr3 SEED=0
make robust-scale LOG_ROOT=<TMP_DIR>/training PHASE=dr3 NUM_ENVS=2048 SEED=0
make robust LOG_ROOT=<RUN_DIR>/evidence/training PHASE=dr3 SEED=0 RUN_NAME=e07_dr3_s0
make metrics LOG=<RUN_DIR>/evidence/training.log OUTPUT=<RUN_DIR>/evidence/training-metrics.json
make eval-suite TRAINING_ROOT=<RUN_DIR>/evidence/training LOAD_RUN=<TRAINING_SUBDIR> OUTPUT_ROOT=<EVAL_DIR>
make ablation-report RUNS_ROOT=runs/P01/e06_ablations BASELINE=runs/P01/ppo_base/e05-summary.json OUTPUT_JSON=runs/P01/e06_ablations/e06-summary.json OUTPUT_MD=runs/P01/e06_ablations/e06-summary.md
make e06-train-batch BATCH_ID=20261012 PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python
make e06-eval-batch BATCH_ID=20261012 PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python
make e06-audit BATCH_ID=20261012 PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python
make e07-train-batch BATCH_ID=20261013 PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python
make e07-eval-batch BATCH_ID=20261013 PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python
make robustness-report BATCH_ID=20261013 RUNS_ROOT=runs/P01/e07_robustness BASELINE=runs/P01/ppo_base/e05-summary.json OUTPUT_JSON=runs/P01/e07_robustness/e07-summary.json OUTPUT_MD=runs/P01/e07_robustness/e07-summary.md
make e08-export BATCH_ID=20261013 PYTHON=/home/sljd/anaconda3/envs/robotics_rl/bin/python
make e09-preflight BATCH_ID=20261013
make e10-validate BATCH_ID=20261013
make e11-validate BATCH_ID=20261013
make e12-validate BATCH_ID=20261013 E11_BATCH_ID=20261013
make e13-validate BATCH_ID=20261014 E11_BATCH_ID=20261013
make e14-validate BATCH_ID=20261014
make e15-validate BATCH_ID=20261015
make e15-terrain-validate BATCH_ID=20261015 M0_BATCH_ID=20261015
make visualize-list
make visualize-dry-run SCENARIO=obstacle
make visualize SCENARIO=locomotion
make visualize SCENARIO=terrain_slope
make visualize SCENARIO=terrain_stairs
make visualize SCENARIO=terrain_low_friction
make viewer LOG_ROOT=<RUN_DIR>/evidence/training LOAD_RUN=<TRAINING_SUBDIR> CHECKPOINT=5
make system
make fault
make report
make test
```

`preflight` 采集 P01 E01 证据。`train` 固定执行 E02 的 64 环境短训练；`scale` 执行 E03 容量阶梯；`baseline` 只接受 E04 的三个种子并固定执行 2048 环境、300 迭代；`ablation` 同样冻结三个种子和训练预算，并只接受 E06 声明的单变量奖励变体；`robust-debug`、`robust-scale`、`robust` 分别执行 E07 调试、容量和正式预算。`metrics` 从完整控制台日志提取最终/最佳训练回报、FPS、timestep 和训练耗时。训练输出直接写入 `LOG_ROOT`。`eval-suite` 使用 E05 的独立评测器依次运行平地、坡道、台阶、随机地形、外力推动和低摩擦场景，不执行训练更新；`ablation-report` 和 `robustness-report` 分别审计 E06/E07 的训练状态、检查点、评估协议、回合数和失败轨迹；`e08-export` 导出自带预处理和动作缩放的 FP32 TorchScript 策略，并在独立 CPU 进程复验；`e09-preflight` 在隔离临时目录编译 catkin 工作区并自动验收 ROS/Gazebo、模型、控制器、传感器、静态稳定性和实时率；`e10-validate` 验证 TF、传感器频率/方向/时间戳，并实际录制和回放 rosbag；`e12-validate` 执行固定路线、暂停/继续和检查点重启恢复；`e14-validate` 采集受控视觉数据并独立验收异常检测；`e15-validate` 复验冻结策略并在六个独立 Gazebo 场景中验收低速 PPO 闭环；`e15-terrain-validate` 验证 5° 坡道、三阶低台阶中的首阶能力和 μ=0.7 地面；`viewer` 加载 Isaac Gym 检查点并显示机器人。`system`、`fault`、`report` 仍为脚手架。

E02 要求种子 0、1 连续各成功一次。Viewer 默认运行 600 个仿真步；它证明图形窗口和检查点加载链路可用，不证明机器人已学会稳定行走。

E03 固定使用种子 0、无头模式和 5 次迭代，并在每一级保存 1 秒间隔的 GPU 显存、利用率和温度采样。除环境数量外不得改变任务、rollout、网络、优化器、地形或传感器配置；任一级失败或峰值显存余量低于 1024 MiB 时停止扩容。

E04 使用上游 `anymal_c_flat` 的 300 迭代默认值和每 50 轮保存规则，每个种子处理 14,745,600 timestep。E05 固定使用最终 `model_300.pt` 进行独立评测；不依据有噪声的训练回报挑选“最好”检查点。

E05 固定评测种子 42，每个场景并行运行 20 个首回合。达到 20 秒超时且未满足跌倒条件记为成功；机体相对高度低于 0.30 m、倾角超过 45 度且连续保持至少 0.20 秒记为跌倒。输出逐回合指标；失败回合额外保存终止前 50 步的状态、动作、力矩与接触力轨迹。

## E07 正式结果

| 阶段 | 总体成功率 | 压力成功率 | 平地成功率 | 随机地形成功率 | 总体跌倒率 |
|---|---:|---:|---:|---:|---:|
| DR0 | 59.17% | 52.33% | 93.33% | 38.33% | 40.83% |
| DR1 | 64.44% | 57.67% | 98.33% | 26.67% | 35.56% |
| DR2 | 78.33% | 74.00% | 100.00% | 53.33% | 21.67% |
| DR3 | 72.22% | 67.67% | 95.00% | 43.33% | 27.78% |

DR1 明显改善低摩擦，但随机地形下降；DR2 的地形课程与推动使压力成功率相对 DR1
提高 16.33 个百分点，是进入 E08 的候选策略。DR3 的压力成功率相对 DR2 下降 6.33
个百分点，因此不因“随机化更多”而自动选用。正式审计共核对 453 条失败轨迹，峰值采样
显存 5647 MiB、最高观测温度 82°C；本地完整报告位于
`runs/P01/e07_robustness/e07-summary.{json,md}`。执行和评测协议通过，但运动 M0 未通过。

## E08 正式结果

E08 没有按单次最高结果挑选策略，而是从冻结的 DR2 三种子总体成功率中选择中位数
seed 2，并导出最终 `model_300.pt`。正式批次 `20261013` 使用种子 42、4 个 Isaac Gym
环境采集 64 个原始观测；没有训练更新，也没有加载优化器状态。48 维观测的顺序、偏移、
缩放、裁剪和上一动作历史，以及 12 维动作的裁剪、0.5 缩放、默认关节位置和 50 Hz
控制频率均封装或记录在导出物中。

- 导出阶段观测预处理最大误差：`0.0`。
- 同设备 eager Actor 与 FP32 TorchScript 最大动作误差：`0.0`。
- 独立进程重新加载后的最大动作误差：`5.5134e-7`，最大关节目标误差：`2.9802e-7`。
- 单线程 CPU、batch 1、1000 次预热和 10000 次计时：P95 `0.02832 ms`，平均
  `0.02452 ms`，约 `40,779 Hz`。
- 独立进程未加载 Isaac Gym、`legged_gym` 或 `rsl_rl`，50 Hz M0 和 100 Hz M1
  推理频率目标均通过。

本地策略、manifest 和原始证据位于 `runs/P01/e08_policy/20261013/`；版本化固定样本是
`fixed_samples/e08_dr2_s2_fp32.json`。E08 只证明导出一致性和独立推理，不表示 E07 的
运动质量 M0 已通过，也不表示 PPO 已接入 Gazebo；后者从 E09 预检开始继续实施。

## E09 正式结果

E09 批次 `20261013` 在提交 `600ff82` 上使用 ROS Noetic、Gazebo 11.15.1 和系统
Python 3.8.10 完成。rosdep、隔离 catkin 编译、URDF 结构检查、Gazebo 启动和运行探针
状态全部为 `0`。模型采用仓库内 primitive 几何，不复制上游网格；12 个执行关节的名称
和初始角度与 E08 契约一致。

- 1 个关节状态控制器和 12 个关节位置控制器全部处于 `running`。
- `/clock`、关节状态、100 Hz IMU、10 Hz LiDAR、15 Hz 320×240 RGB 和深度话题均收到消息。
- 开启这些目标传感器后的 10 秒正式采样实时率为 `0.99905`，通过不低于 0.8 的要求。
- 机体高度维持在约 `0.543548 m`，高度跨度 `3.30e-8 m`，水平漂移约 `3.32e-6 m`。
- 最大滚转约 `6.04e-5 rad`，最大俯仰约 `4.57e-6 rad`，未出现弹飞、穿模或持续滑动。

正式证据位于 `runs/P01/e09_gazebo/20261013/evidence/`，隔离构建和运行缓存位于工作区
`tmp/e09-formal-20261013/`。Mesa 打印了一条 3D 纹理压缩的驱动提示，但 RGB-D 消息和
实时率验收均正常。E09 证明最小模型与场景稳定启动；尚未验证完整 TF、各话题统计频率、
传感器方向或 rosbag 回放，也尚未让 E08 PPO 策略控制 Gazebo 机器人。

## E10 正式结果

E10 批次 `20261013` 在提交 `b2a581e` 上使用 ROS Noetic、Gazebo 11.15.1 和系统
Python 3.8.10 完成。rosdep、隔离 catkin 编译、URDF、Gazebo 启动、TF 图、实时探针、
LZ4 录包和独立 ROS master 回放的状态全部为 `0`。

- TF 树包含 22 个 frame、21 条边，唯一根为 `base_footprint`；无环、无重复父级，
  `/tf` 和 `/tf_static` 均只有 `robot_state_publisher` 一个实时发布者。
- 关节状态和 IMU 均为 100 Hz，LiDAR 为 10 Hz，RGB、深度和点云均约为 15 Hz；所有
  时间戳单调，实时高频传感器 P95 延迟不超过 0.007 s，延迟未持续增长。
- 相机光学 Z 轴正确映射至机器人 +X；正前方标定物的 LiDAR 距离约 1.8501 m，中心深度
  约 1.4900 m，点云、RGB/深度尺寸和 4 点参考路径检查均通过。
- 正式 LZ4 bag 时长 14 s、共 18,940 条消息、约 112.3 MB，包含 `/clock`、完整 TF、
  IMU、关节、LiDAR、RGB、深度、点云和参考路径。关闭 Gazebo 后真实回放再次通过全部
  频率、时间、TF 和方向验收。

正式证据位于 `runs/P01/e10_sensors/20261013/evidence/`，包括 bag、`frames.pdf`、
`tf_echo`、实时/回放 JSON 和每一步状态；隔离运行缓存位于工作区
`tmp/e10-formal-20261013/`。E10 证明导航前的坐标、时间和传感器链正确，但不单独证明
SLAM、定位或导航能力；后者由 E11 M0 继续验证。

## E11 M0 正式结果

E11 M0 批次 `20261013` 在提交 `a8d102b` 上使用 ROS Noetic、Gazebo 11.15.1、
GMapping 1.4.2、AMCL/map_server 1.17.3 和系统 Python 3.8.10 完成。rosdep、隔离 catkin
编译、建图启动、探索、地图保存/审计、定位启动、四路线评测、TF 图和 `tf_echo` 的
11 个状态全部为 `0`。

- GMapping 保存的地图为 320×320、0.05 m/格，包含 30,079 个已知格和 1,247 个占用格；
  尺寸、分辨率、已知区域、障碍结构和未知边界检查全部通过。
- `map → odom → base_footprint` 完整，GMapping/AMCL 负责 `map → odom`，M0 里程计适配器
  独占 `odom → base_footprint`。
- 直线、矩形、原路返回和闭环共采集 456 个定位样本；平均位置误差 `0.03102 m`，平均
  航向误差 `1.7516°`，均优于 M0 的 `0.25 m` 和 `10°` 门槛。
- 最大位置误差 `0.12295 m`，最大航向误差 `8.6870°`；5 次带受控初始偏差的 AMCL
  重定位全部成功，成功率 `100%`，高于 M0 的 `80%` 门槛。

正式地图、TF 图和评测 JSON 位于 `runs/P01/e11_navigation/20261013/evidence/`；隔离构建、
ROS/Gazebo 日志和 Python 缓存位于工作区 `tmp/e11-formal-20261013/`。这一结果严格限定为
M0 导航验证：运动适配器使用固定种子、有界噪声的仿真真值并以运动学方式移动模型，真值
只进入独立评测器。因此它不证明 E11 M1 的 IMU/关节/接触融合腿式状态估计，也不证明
E15 PPO 策略已经接入 Gazebo。

## E12 M0 正式结果

E12 M0 批次 `20261013` 在提交 `a6c699d` 上使用 ROS Noetic、Gazebo 11.15.1、E11
保存地图和 ANYmal C 专业模型完成。rosdep、隔离 catkin 编译、模型展开/URDF、首次任务
进程、恢复任务进程及最终审计的 6 个状态全部为 `0`；模型审计识别 45 个网格和 12 个
执行器传动。

- `warehouse_route_01` 的 4 个必需检查点全部完成，检查结果全部通过，无跳过、无重试，
  自动重算路线完成率为 `100%`。
- 逐点位置误差为 `0.1240～0.1766 m`，最大航向误差 `10.5042°`，均在路线控制器的
  `0.18 m` 与 `0.20 rad` 到达容差内。
- 任务运行中暂停和继续各 1 次；第一个检查点完成后关闭整套 ROS/Gazebo，再从持久化
  索引 `1` 恢复，既有记录未丢失，最终状态为 `FINISHED`。
- 每个检查点都记录目标/实际位姿、误差、耗时、重试数、检查结果、失败原因和必需标记；
  必需检查点配置若声明 `skip` 会在加载路线时被拒绝。

正式路线、状态、事件、逐点摘要、模型审计和最终验收位于
`runs/P01/e12_patrol/20261013/evidence/`；隔离构建、ROS/Gazebo 日志、Python 缓存和
展开 URDF 位于工作区 `tmp/e12-formal-20261013/`。ANYmal C 资产来自已固定的
`legged_gym` 提交 `8fa29acc6fd1910c3d9659eef6310bdd301cde0a`，保留 ANYbotics
BSD-3-Clause 许可证；E09 静态稳定性及 E10 实时/rosbag 回放回归也已在 `tmp/` 调试批次
通过。E12 仍以 E11 M0 运动学适配器执行平面运动，不代表腿式动力学、局部避障或
PPO-Gazebo 控制已经完成。

## E13 M0 正式结果

E13 M0 批次 `20261014` 在提交 `b929440` 上使用 E11 正式地图、ROS Noetic、Gazebo
11、move_base 1.17.3、GlobalPlanner 和 DWAPlannerROS 完成。五种冻结场景各重复两次，
rosdep、隔离 catkin 编译、场景运行和独立审计的状态全部为 `0`。

- 8 个可通行回合全部到达目标，路线完成率 `100%`，高于 M0 的 `90%` 门槛。
- 10 个回合均无物理 footprint 碰撞，碰撞回合比例 `0%`，低于 `8%` 上限。
- 静态障碍和动态横穿场景的最大局部重规划延迟为 `0.102 s`，低于 `1 s` 上限。
- 两次完全封堵均停止于起点附近，最终速度指令为 `0.0 m/s`，结果为 `safe_stop`。
- 单静态障碍的最小物理间距为 `0.01326 m`；冻结结果中的 `minimum_clearance_m`
  额外扣除了 `0.02 m` 评估裕量，因此最小记录值为 `-0.00674 m`，不代表物理接触。
- 正常、失败和恢复三类记录齐全，每回合均保存停止次数、路径长度、绕行耗时、目标误差
  和最终结果。

正式逐回合指标、规划器配置、地图和审计位于
`runs/P01/e13_obstacle_avoidance/20261014/evidence/`；隔离构建、ROS/Gazebo 日志和缓存位于
工作区 `tmp/e13-formal-20261014/`。这一结果仍严格限定为 M0：E11 运动学适配器执行
平面速度指令，真值只进入独立碰撞/路径评测，不证明腿式动力学、M1 状态估计或
PPO-Gazebo 控制。

## E14 M0 正式结果

E14 M0 批次 `20261014` 在提交 `fc2fb14` 上使用 ROS Noetic、Gazebo 11.15.1、
OpenCV 4.5.5 和 ANYmal C 完成。七个独立采集批次覆盖正面/偏轴视角、1.50～2.35 m
距离、降低光照、0～25% 遮挡和七种背景；整批分配到训练、验证或测试集，没有相邻帧
跨集合。rosdep、隔离 catkin 编译、场景采集和独立审计的 4 个状态全部为 `0`。

- 五类每批各采集 3 帧，共 105 张图像；测试集包含两个未见批次、30 张图像。
- 正常、异物、状态变化、仪表越界和烟火代理各有 6 张测试图像，逐类 Precision、Recall
  和 F1 均为 `1.0`，Macro-F1 为 `1.0`，高于 M0 的 `0.80` 门槛。
- 105 条预测完整，生成 84 条带置信度、仿真时间、机器人位姿、目标真值位置和证据图像
  路径的离线异常事件；误检/漏检库为空。
- 数据批次、每类帧数、帧序号、样本唯一性、预测完整性和事件契约审计全部通过。
- 在线 ROS 节点另以无界面演示实测四种异常均能经 5 帧窗口/3 帧确认后各发布一次事件，
  并保存标注证据图像。

正式数据集、预测、事件、错误库、混淆矩阵和审计位于
`runs/P01/e14_anomaly_detection/20261014/evidence/`；隔离构建、ROS/Gazebo 日志和缓存位于
工作区 `tmp/e14-formal-20261014/`。当前 HSV 规则算法是可替换的受控仿真基线；彩色目标
不证明真实烟火、仪表或工业异常泛化能力。算法边界与稳定事件接口见
[`interfaces/anomaly_detection.md`](interfaces/anomaly_detection.md)。

## E15 M0 正式结果

E15 M0 批次 `20261015` 在提交 `6a1a2f3` 上使用 ROS Noetic、Gazebo 11.15.1、系统
Python 3.8.10、PyTorch 1.9.0+cu102 和冻结 E08 DR2 seed-2 策略完成。离线回放、rosdep、
隔离 catkin 编译、六个独立 Gazebo 场景及最终审计均成功，43 项检查全部通过。

- 64 个冻结样本的最大动作误差为 `5.5134e-7`，最大关节目标误差为 `2.9802e-7`；
  推理进程未加载 Isaac Gym、`legged_gym` 或 `rsl_rl`。
- 悬空标定平均关节目标误差为 `0.01650 rad`，目标均在显式关节范围内。
- 零速站立 8 秒的最大水平漂移为 `0.000154 m`，最大倾角为 `0.01471 rad`，四足接触。
- 独立低速场景的前进、后退和侧向位移分别为 `0.1722 m`、`-0.1311 m` 和
  `0.2839 m`；正向转角为 `0.1537 rad`。
- 六个场景的稳态策略频率均为 `50 Hz`，最大 P95 推理延迟为 `2.279 ms`；未出现
  safe-stop，正式场景最大关节速度为 `7.670 rad/s`。
- 策略节点不订阅 Gazebo 真值；机体线速度来自接触足腿式估计，`model_states` 仅由独立
  验收探针读取。默认低层为 Gazebo 原生 1 kHz 位置环，PD 和 ANYdrive LSTM 仅作对照。

正式配置、离线回放、逐场景 JSON、话题清单、日志和审计位于
`runs/P01/e15_policy_integration/20261015/evidence/`；隔离构建与运行缓存位于工作区
`tmp/e15-formal-20261015/`。E15 M0 严格对应执行手册第 1～4 步，不表示坡道/台阶/低摩擦、
`move_base` 或完整 PPO 巡检路线已经完成；这些属于 E15 M1。

## E15 M1 地形正式结果（未通过）

E15 M1 地形批次 `20261015` 在提交 `8094655` 上使用同一冻结策略、ROS Noetic、Gazebo
11.15.1 和原生位置控制器执行。rosdep、隔离 catkin 编译及三个场景进程均成功；独立审计
仅有 `low_friction.forward_progress` 和 `low_friction.safe` 两项失败，因此不能标记阶段完成。

- 5° 上坡前进 `0.2402 m`，跨越经审计坡面高程 `0.0210 m`，最大倾角 `0.0830 rad`。
- 三阶场景中的首阶高度为 1 cm；机器人前进 `0.1074 m`，足端最大抬升 `0.0090 m`，
  无 safe-stop。该结果不表示已连续登完三阶。
- μ=0.7 地面前进量为 `-0.0103 m`，并触发 `base_height_limit`；这是正式失败结果。
- 三场景策略频率均为 50 Hz，最大 P95 推理延迟 `2.093 ms`，最大关节速度
  `8.747 rad/s`。Gazebo 模型/足端真值仍只由独立探针读取，不反馈给策略。

正式证据位于 `runs/P01/e15_terrain/20261015/evidence/`，运行中间产物位于
`tmp/e15-terrain-formal-20261015/`。下一项工作是改善低滑移步态和低摩擦稳定性，再重跑
同一冻结协议；在地形审计通过前，不进入 `move_base`—PPO 完整巡检路线的正式验收。

E04/E06～E15 的批量训练、评测、导出、仿真预检、温控与结果审计脚本位于 `scripts/experiments/`，并采用 `p01_e<阶段>_<动作>_<对象>` 命名。脚本不写死工作区路径或依赖个人 `.codex` 工具目录；完整参数、执行顺序、续跑规则和温控阈值见 [`scripts/README.md`](scripts/README.md)。`tmp/` 只保留调试、构建、容量测试等中间产物，不作为正式入口。

## 可视化场景入口

`make visualize-list` 列出模型、传感器、建图、定位、巡检、动态避障、异常检测、PPO
平地运动和三个 PPO 地形场景；
`make visualize SCENARIO=<名称>` 默认打开 Gazebo，并在适用场景同时打开 RViz。巡检和
避障场景会自动运动，异常检测场景会循环显示五类状态并发布确认事件，`locomotion` 会
循环执行站立、前后、侧移和转向。运行日志和结果统一写入工作区顶层
`tmp/visual-demo/`，不会覆盖正式证据。

场景不是硬编码在启动器中的。新增 ROS 功能时，可以编写一个组合 launch 并通过自定义
YAML 注册，无需修改 Python；注册格式、可用路径变量和示例见
[`interfaces/visualization.md`](interfaces/visualization.md)。除 `locomotion` 外的导航/巡检
可视化仍使用 E11 M0 运动学适配器；E15 M1 地形与控制接入通过后才会把 `move_base` 和完整巡检路线
切换到 PPO 腿式控制。

## 目录

- `configs/`：PPO、Gazebo、路线和接口配置。
- `interfaces/`：观测、动作、ROS Topic/TF 契约。
- `fixed_samples/`：离线接口回归样本。
- `scripts/`：版本化实验编排、资源监控和只读审计入口。
- `ros_ws/`：P01 独立 catkin 工作区。
- `runs/`、`reports/`：本地实验与报告，不提交大型产物。
- `release/`：`p01-locomotion-patrol` 版本化交付包。
