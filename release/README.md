# 生产发布目录

`production.yaml` 是完整系统唯一读取的发布选择文件，记录当前策略、manifest、actuator 和
已接受的组件证据。生产组合入口是 `configs/runtime/system.yaml`，操作入口是：

```bash
make system
```

策略发布包至少包含：

```text
artifact/
├── policy.pt
├── manifest.json
├── fixed_samples.json
├── protocol.json
└── export-summary.json
evidence/
├── independent-inference.json
├── export.log
├── inference.log
└── experiment-metadata.txt
```

发布前必须校验 `manifest.json` 的 SHA-256、48×12 接口、50 Hz 控制周期、关节顺序、输入
新鲜度、动作限制、安全停车和固定样本误差。只有 `policy.pt` 不能构成安全发布。

系统级验收批次不写回 `production.yaml`，因为该文件本身参与被验收配置的指纹计算；当前
批次、配置指纹、结论和已知限制集中记录在 `docs/ACCEPTANCE.md`，避免循环溯源。

大模型、训练日志和正式证据保留在 `runs/`；开发训练、构建、缓存和诊断输出只写到工作区
顶层 `tmp/`。
