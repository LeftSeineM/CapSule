# 回放与归档资产

中文版本。English version: [REPLAYS.en.md](REPLAYS.en.md)。

回放是重要的可复用资产。它把历史动作、观测和结果变成可反复检查的材料，但继续使用 Skill、Scene、Experience 三类：

- 执行回放的程序是一个 Skill，例如 `ex001-tower-real2sim-replay@0.1.0`。
- 回放所需的模型、场景、轨迹、观测和录像快照属于对应 Scene 版本。
- 回放能证明什么、使用哪些输入、验证边界和已知差异属于 Experience，并由 Skill 的 `evidence/` 给出结果。

## 当前例子

`scenes/sim/ex001-tower-65/1.0.0/replay/` 保存归档输入和录像；`skills/sim/ex001-tower-real2sim-replay/0.1.0/` 读取它们执行回放。回放器不内嵌另一份数据副本。

在仓库根目录运行：

```text
python -m pip install -r requirements-replay.txt
python scripts/verify.py --scope offline
python skills/sim/ex001-tower-real2sim-replay/0.1.0/skill.py --verify
```

`--verify` 不上机，只加载 Scene 并检查保存端点。指定 `--track` 与 `--event` 可以在支持图形桌面的环境打开交互回放。

## 如何使用一类归档资产

1. 从 Library 找到回放 Skill，阅读版本、依赖和证据。
2. 核对对应 Scene 版本与 SHA-256，确认输入没有改变。
3. 按声明的离线环境运行验证，再决定是否进行交互回放或进一步分析。
4. 保留新结果并关联原始版本；不要覆盖原证据。
5. 如果回放用于研究结论，说明它是轨迹驱动的运动学回放、物理仿真、真机实拍还是人工拼接，不能把不同类型的证据合并计数。

## 哪些历史脚本可以迁入

脚本都可以保留公开，但进入仓库时按职责归类。一个大的连贯模块可以作为一个 L2/L3 Skill，其内部文件保留为依赖。能独立调用、有明确输入输出和检查方式的小函数或小脚本，才登记为单独的低层 Skill。历史运行源码、试验变体和日志先经摘要去重和依赖检查；有独特诊断价值的版本标为实验性并记录来源，不用时间戳制造虚假的技能数量。
