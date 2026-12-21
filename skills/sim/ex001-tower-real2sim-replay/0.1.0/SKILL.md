# EX001 搭塔 Real2Sim 归档回放 0.1.0

中文版本。English version: [SKILL.en.md](SKILL.en.md)。

## 用途

读取独立的 EX001 65 号 Scene 数据，在 MuJoCo 中按存档轨迹回放。`--verify` 核对三条轨迹的全部保存端点，交互模式可切换轨迹、事件、播放与步进。

## 入口

从仓库根目录执行：

```text
python skills/sim/ex001-tower-real2sim-replay/0.1.0/skill.py --verify
python skills/sim/ex001-tower-real2sim-replay/0.1.0/skill.py --track 3 --event 7
```

第二条命令需要可用的图形桌面。也可在本目录运行 `python example.py` 执行离线验证。

## 依赖与数据

需要 Python、NumPy、MuJoCo；交互模式还使用 MuJoCo Viewer。Scene 数据位于 `scenes/sim/ex001-tower-65/1.0.0/replay/`。`source/` 保留轨迹构建、对照、渲染和 Isaac Sim 重放脚本；Isaac 部分需要原 Isaac Lab 与 GPU 环境，未包含在当前运行验证中。

## 验证边界

当前已验证：当前审计环境的 NumPy 与 MuJoCo 成功加载场景并核对三条轨迹的保存端点。交互窗口和原 Isaac Sim 宿主未在本次审计中重跑。回放为归档轨迹驱动的运动学过程，不是重新求解动力学，也不代表实机动作已完成独立复验。
