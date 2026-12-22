# 运行环境与依赖

中文版本。English: [README.en.md](README.en.md)。

环境分为已验证、部分可用、外部待安装和未核验。此目录记录如何准备依赖，不代表供应商 SDK 或大型宿主软件可以公开再分发。

| 环境 | 已观察或声明的版本 | 状态与证据 |
| --- | --- | --- |
| 归档回放 | Python 3.12.7、NumPy 1.26.4、MuJoCo 4.0.1 | 已验证，见 `requirements-replay.txt` 和回放 Skill 的证据 |
| 几何/计算 | NumPy、SciPy、Pillow、OpenCV 等，具体以各版本声明与源码为准 | 部分导入与最小试算已做，尚未固化统一环境锁 |
| Isaac Sim/Lab | Python 3.11、Isaac Lab 2.3.2.post1、Isaac Sim 5.1.0、PyTorch 2.7.0、CUDA 12.8 | 来自原项目约束；当前审计环境未安装，未执行验证 |
| RoboDojo | 原 Worker Runtime、SharedSkills、场景几何与历史数据 | 外部依赖未随仓库完整分发 |
| EX001 厂商 SDK | 原归档运行记录中出现 SDK 1.0.9；当前未导入 SDK | 只有调用层源码，未连接硬件 |

## 最小复现

[使用与依赖核对](../library/USAGE.md) · [全部版本依赖线索](../library/skill-versions.md)。静态 imports 和声明依赖用于环境排查，部分原模块、SDK、数据及动态加载依赖仍需按实际宿主恢复。

```text
python -m pip install -r requirements-replay.txt
python scripts/verify.py --scope offline
```

`environments/isaac-sim.constraints.txt` 是来源约束记录，不是已验证的环境锁。当前能够以仓库内固定依赖直接重建并验证的是离线归档回放和 `pixel-error` 离线示例。
