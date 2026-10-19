# QRS Patrol 使用手册

本手册按实际操作顺序编排：环境检查 → 完整系统 → 强化学习训练 → 图形验证 → 运行维护。
所有命令默认在 `qrs-patrol` 仓库根目录执行；构建、缓存和临时运行结果必须写到工作区顶层
`/home/sljd/Desktop/code/robotics_workspace/tmp/`。

## 1. 第一次使用

固定软件栈为 Ubuntu 20.04、ROS Noetic、Gazebo 11、Python 3.8、Isaac Gym Preview 4、
PyTorch 1.10.0+cu113，以及仓库固定版本的 `legged_gym` 和 `rsl_rl`。强化学习命令默认使用：

```text
/home/sljd/anaconda3/envs/robotics_rl/bin/python
```

先运行不打开窗口的检查：

```bash
cd /home/sljd/Desktop/code/robotics_workspace/qrs/qrs-patrol
make smoke
make ros-build
make system-dry-run HEADLESS=1
make test
```

`make ros-build` 把 catkin 的 build/devel 放到工作区顶层 `tmp/qrs-catkin/`，不会污染
`ros_ws/`。如需使用另一套 Preview 4 Python，在命令后追加
`RL_PYTHON=/绝对路径/python`。

## 2. 完整系统的基本命令

| 命令 | 作用 | 窗口 |
|---|---|---|
| `make system` | 启动默认工业场景、ANYmal C、运动策略、导航、巡检、感知、安全监督和 RViz | 有 |
| `make system SCENE=<场景ID>` | 启动指定工业场景；有效 ID 见场景手册 | 有 |
| `make system HEADLESS=1` | 启动完整节点链但不显示 Gazebo/RViz | 无 |
| `make system-dry-run HEADLESS=1` | 校验配置并打印最终 `roslaunch`，不启动节点 | 无 |
| `make visualize-list` | 列出 Gazebo/RViz 功能场景 | 无 |
| `make rl-algorithms` | 列出已实现的强化学习算法 | 无 |
| `make rl-visualize-list` | 列出 Isaac Gym Viewer 场景 | 无 |

日常完整演示只需：

```bash
make system
```

启动后应同时看到 Gazebo 中的四足机器人和 RViz 中的地图、激光、定位、规划与轨迹。按启动
终端中的 `Ctrl-C` 停止；启动器会先让 ROS/Gazebo 正常退出，再处理超时进程。全部工业场景
及功能场景命令只在[场景与启动命令](SCENARIOS.md)维护。

## 3. 强化学习代码和算法选择

```bash
make rl-algorithms
```

| `ALGORITHM` | 仓库内算法代码 | 网络/存储 | 当前用途 |
|---|---|---|---|
| `ppo` | `training/backends/ppo.py::PPO` | 无状态 MLP、on-policy rollout | 生产基线，可导出 |
| `ppo_lstm` | `training/backends/ppo_lstm.py::PPOLSTM` | LSTM Actor/Critic、序列 mask 和隐藏状态 | 部分可观测实验，暂不发布 |
| `a2c` | `training/backends/a2c.py::A2C` | 无状态 MLP、on-policy rollout | PPO 对照算法 |
| `sac` | `training/backends/sac.py::SAC` | 高斯 Actor、双 Q、经验回放 | off-policy 实验，暂不发布 |

`ppo.py` 现在包含完整 PPO 类：采样 transition、GAE 回报、概率比、裁剪 surrogate、裁剪
value loss、熵正则、KL 自适应学习率和梯度裁剪。固定的 `rsl_rl` 只继续提供
`OnPolicyRunner`、Actor-Critic 和 rollout storage。

PPO-LSTM 不是另一种损失函数，而是“同一 PPO 更新 + 循环 Actor/Critic”。显式的
`PPOLSTM` 类会拒绝非循环网络；`ActorCriticRecurrent` 负责 LSTM，`PPO` 负责保存/读取隐藏
状态、序列 mask 和回合结束重置。配置在 `configs/algorithms/ppo_lstm.yaml`。

## 4. 训练命令

### 4.1 参数含义与统一原则

- 每次使用新的 `LOG_ROOT`；训练器为防止混淆会拒绝覆盖非空目录。
- `LOG_ROOT` 使用 `../../tmp/rl/...`，保证输出位于工作区顶层 `tmp/`。
- 四种算法的公平对比必须使用相同的 `TASK`、`NUM_ENVS`、`ITERATIONS` 和 `SEED`。
- 固定任务每个 iteration 采集 24 个 vector steps，因此环境交互量为
  `NUM_ENVS × 24 × ITERATIONS`。
- 相同环境交互量不等于相同梯度更新次数：PPO 家族按 rollout 做多轮更新，SAC 按经验回放
  配置更新。这是算法本身的差异，不应通过偷偷改变外层训练预算来掩盖。
- 先完成统一的 64 环境链路检查，再运行统一的 512 环境对比。1024、2048 环境或更长训练
  只属于算法专属调优，不得与统一对比结果混在一起。
- 公平对比至少运行种子 0、1、2，并分别使用新目录。

训练分为三种用途：

| 用途 | `NUM_ENVS` | `ITERATIONS` | 每种子环境交互量 | 能否用于算法结论 |
|---|---:|---:|---:|---|
| 链路检查 | 64 | 5 | 7,680 | 否，只证明代码和检查点链路 |
| 统一对比 | 512 | 300 | 3,686,400 | 可以，但必须使用至少 3 个种子 |
| 专属调优 | 按算法调整 | 按算法调整 | 不统一 | 不能直接与统一对比横向排名 |

### 4.2 统一链路检查

下面四条命令除算法名和输出目录外完全一致：

```bash
make rl-train \
  ALGORITHM=ppo \
  TASK=anymal_c_flat \
  LOG_ROOT=../../tmp/rl/smoke/ppo-seed0 \
  NUM_ENVS=64 ITERATIONS=5 SEED=0

make rl-train \
  ALGORITHM=ppo_lstm \
  TASK=anymal_c_flat \
  LOG_ROOT=../../tmp/rl/smoke/ppo-lstm-seed0 \
  NUM_ENVS=64 ITERATIONS=5 SEED=0

make rl-train \
  ALGORITHM=a2c \
  TASK=anymal_c_flat \
  LOG_ROOT=../../tmp/rl/smoke/a2c-seed0 \
  NUM_ENVS=64 ITERATIONS=5 SEED=0

make rl-train \
  ALGORITHM=sac \
  TASK=anymal_c_flat \
  LOG_ROOT=../../tmp/rl/smoke/sac-seed0 \
  NUM_ENVS=64 ITERATIONS=5 SEED=0
```

链路检查只验证环境创建、采样、反向传播、保存和加载，不能证明机器人已经学会行走。

### 4.3 统一公平对比

先对种子 0 运行四种算法；确认显存容量和日志正常后，以相同参数重复种子 1、2：

```bash
make rl-train \
  ALGORITHM=ppo \
  TASK=anymal_c_flat \
  LOG_ROOT=../../tmp/rl/compare/ppo-seed0 \
  NUM_ENVS=512 ITERATIONS=300 SEED=0

make rl-train \
  ALGORITHM=ppo_lstm \
  TASK=anymal_c_flat \
  LOG_ROOT=../../tmp/rl/compare/ppo-lstm-seed0 \
  NUM_ENVS=512 ITERATIONS=300 SEED=0

make rl-train \
  ALGORITHM=a2c \
  TASK=anymal_c_flat \
  LOG_ROOT=../../tmp/rl/compare/a2c-seed0 \
  NUM_ENVS=512 ITERATIONS=300 SEED=0

make rl-train \
  ALGORITHM=sac \
  TASK=anymal_c_flat \
  LOG_ROOT=../../tmp/rl/compare/sac-seed0 \
  NUM_ENVS=512 ITERATIONS=300 SEED=0
```

种子 1、2 只修改 `SEED` 和目录尾部，例如 PPO-LSTM 的种子 1：

```bash
make rl-train \
  ALGORITHM=ppo_lstm \
  TASK=anymal_c_flat \
  LOG_ROOT=../../tmp/rl/compare/ppo-lstm-seed1 \
  NUM_ENVS=512 ITERATIONS=300 SEED=1
```

四种算法每个种子都采集 3,686,400 次环境 transition。比较时使用相同六场景评测器，报告
三个种子的均值、离散程度和失败回合，不能只挑最好的一次。

### 4.4 算法专属调优

统一对比完成后，才可以为了寻找各算法上限而改变预算：

| 算法 | 可尝试的调优方向 | 注意事项 |
|---|---|---|
| PPO | 512 → 1024 → 2048 环境，保持 300 iterations | 每一级记录显存，余量低于 1 GiB 时停止 |
| PPO-LSTM | 优先保持 512 环境，调整隐藏层和序列容量 | 循环状态额外占用显存，不能假定能直接扩到 2048 |
| A2C | 与 PPO 使用相同容量阶梯 | 单独报告其方差和收敛稳定性 |
| SAC | 调整 replay、update-to-data ratio，必要时延长到 1000 iterations | 这属于专属调优，不再是统一交互预算 |

SAC 默认在 replay 中累计 4096 条 transition 后开始更新，经验回放位于 CPU；必须检查
`training-result.json` 中的 `gradient_updates`，不能把只有预热或极少更新的检查点当成有效
训练结果。

### 4.5 训练输出

每次训练根目录包含：

```text
<LOG_ROOT>/
├── algorithm.json         实际算法、网络和超参数
├── training-result.json   状态、真实运行目录、最终检查点和统计
└── <时间戳运行目录>/      TensorBoard 日志与 model_*.pt
```

## 5. 验证命令

### 5.1 先检查，不打开窗口

dry-run 会读取 `training-result.json`、核对算法与检查点，并打印最终 Viewer 计划：

```bash
make rl-validate-dry-run ALGORITHM=ppo \
  LOG_ROOT=../../tmp/rl/compare/ppo-seed0 SCENARIO=flat_tracking STEPS=1200

make rl-validate-dry-run ALGORITHM=ppo_lstm \
  LOG_ROOT=../../tmp/rl/compare/ppo-lstm-seed0 SCENARIO=flat_tracking STEPS=1200

make rl-validate-dry-run ALGORITHM=a2c \
  LOG_ROOT=../../tmp/rl/compare/a2c-seed0 SCENARIO=flat_tracking STEPS=1200

make rl-validate-dry-run ALGORITHM=sac \
  LOG_ROOT=../../tmp/rl/compare/sac-seed0 SCENARIO=flat_tracking STEPS=1200
```

### 5.2 打开 Viewer 观察机器人运动

下面四条命令分别加载四种算法的最终检查点；关闭窗口或在终端按 `Ctrl-C` 结束：

```bash
make rl-validate ALGORITHM=ppo \
  LOG_ROOT=../../tmp/rl/compare/ppo-seed0 SCENARIO=flat_tracking STEPS=1200

make rl-validate ALGORITHM=ppo_lstm \
  LOG_ROOT=../../tmp/rl/compare/ppo-lstm-seed0 SCENARIO=flat_tracking STEPS=1200

make rl-validate ALGORITHM=a2c \
  LOG_ROOT=../../tmp/rl/compare/a2c-seed0 SCENARIO=flat_tracking STEPS=1200

make rl-validate ALGORITHM=sac \
  LOG_ROOT=../../tmp/rl/compare/sac-seed0 SCENARIO=flat_tracking STEPS=1200
```

把 `SCENARIO` 改为以下任一值即可使用同一检查点检查不同能力：

| 场景 | 重点观察 |
|---|---|
| `flat_tracking` | 平地步态、速度跟踪、身体振荡 |
| `slope` | 上下坡姿态和足端接触 |
| `stairs` | 抬脚高度、落脚和卡台阶 |
| `random_terrain` | 混合地形泛化 |
| `push` | 横向推扰后的恢复 |
| `low_friction` | 打滑、转向和稳定性 |

例如验证 PPO-LSTM 的抗推扰和 SAC 的随机地形：

```bash
make rl-validate ALGORITHM=ppo_lstm \
  LOG_ROOT=../../tmp/rl/compare/ppo-lstm-seed0 SCENARIO=push STEPS=1800

make rl-validate ALGORITHM=sac \
  LOG_ROOT=../../tmp/rl/compare/sac-seed0 SCENARIO=random_terrain STEPS=1800
```

只有 Viewer 中看到机器人动起来还不够。必须同时比较成功率、跌倒率、速度误差、能耗/动作
平滑性，并在相同种子和场景下复现。六个场景的定义和生产 PPO 的直接显示命令见
[场景手册](SCENARIOS.md)。

## 6. 运行状态、故障和恢复

主要 ROS 接口：

| 接口 | 含义 |
|---|---|
| `/p01/system/health` | 当前状态、问题、资源占用和恢复次数 |
| `/p01/system/events` | 状态切换、安全停车和恢复事件 |
| `/p01/system/recover` | 问题清除后的显式恢复服务 |
| `/p01/fault/inject` | 仅在显式允许时接受仿真故障 |

```bash
rostopic echo /p01/system/health
rostopic echo /p01/system/events
```

`SAFE_STOP` 是锁存状态。确认问题消失后执行：

```bash
rosservice call /p01/system/recover
```

受控故障注入命令和全部故障 ID 见[场景手册](SCENARIOS.md#64-系统故障)。普通
`make system` 默认拒绝故障注入。

## 7. 文件位置和文档阅读顺序

| 位置 | 内容 |
|---|---|
| `configs/runtime/` | 生产系统、运动、场景、感知和验收参数 |
| `configs/algorithms/` | 强化学习算法选择和超参数覆盖 |
| `src/qrs_patrol/training/` | 训练算法、Runner、评测、Viewer 和导出 |
| `src/qrs_patrol/locomotion/` | 生产运动接口、推理和控制计算 |
| `ros_ws/src/` | ROS 节点、launch、模型、场景、地图和 RViz |
| `release/production.yaml` | 当前生产策略及证据选择 |
| `runs/` | 已冻结的正式证据，不作为临时输出目录 |
| `../../tmp/` | 构建、缓存、日志和开发训练结果 |

继续阅读时按需求选择：场景命令看 `SCENARIOS.md`，目录和代码职责看 `ARCHITECTURE.md`，
改参数看 `CONFIGURATION.md`，添加算法/功能看 `DEVELOPMENT.md`，正式结论看
`ACCEPTANCE.md`。这些文档各自维护一种信息，不重复保存完整命令表。

## 8. 常见问题

**Viewer 打不开**：先执行对应的 `rl-validate-dry-run`；再检查 NVIDIA 驱动、`DISPLAY` 和
Preview 4 Conda 环境。当前终端检测不到 GPU 时不要启动正式训练。

**有检查点但机器人不会走**：5 次更新只验证链路；增加训练预算，并先看训练 reward、速度
跟踪和跌倒统计，再检查奖励、观测尺度与动作范围。

**机器人像车一样平移**：`patrol` 是任务状态机的运动学回归。观察关节抬脚应使用
`locomotion`、`integrated_patrol`、`make system` 或本手册的 Isaac Gym Viewer。

**策略与算法不匹配**：验证命令会比较 `ALGORITHM` 和 `training-result.json`。使用训练时
相同的算法名和 `LOG_ROOT`，不要手工交换不同结构的检查点。

**修改配置后无法启动**：依次运行 `make test`、`make system-dry-run HEADLESS=1`；再按
[配置手册](CONFIGURATION.md)检查参数所有权，避免在组合层复制组件内部参数。
