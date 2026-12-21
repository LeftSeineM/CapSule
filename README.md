<div align="center">

# CapSule

**Code-as-Policy Sim–Real Units with Loop-verified Evidence**

面向机器人研究与工程开发的可执行技能共享基石。

[在线站点](https://leftseinem.github.io/CapSule/) · [English](README.en.md) · [能力库](library/README.md) · [研发 SOP](docs/SOP.md) · [参与贡献](CONTRIBUTING.md)

[![CapSule 研发闭环](docs/figures/sop-zh.png)](docs/SOP.md)

</div>

## 从已有能力开始

| Skill | Scene | Experience |
| --- | --- | --- |
| 查找原语、局部技能、组合和任务脚本 | 查找可复用的仿真场景和真机布置 | 查看验证证据、迁移方法和适用范围 |
| [技能目录](library/skills.md) | [场景目录](library/scenes.md) | [经验目录](library/experience.md) |

CapSule 将仿真与真机的实现和证据分别登记。高层 Skill 可以调用低层 Skill，调用树支持跨层组合。参见[架构说明](docs/ARCHITECTURE.md)与[笔入笔筒调用树示意](docs/SKILL_TREE.md)。

## 跑一个离线示例

    python skills/shared/pixel-error/1.0.0/example.py

该示例计算目标和夹爪之间的图像像素误差。[源码](skills/shared/pixel-error/1.0.0/skill.py) · [验证记录](skills/shared/pixel-error/1.0.0/evidence/validation.json)。目录中标为待迁移的能力仍在整理。

### 复现 65 号归档回放

在 Python 3.12 环境安装 `pip install -r requirements-replay.txt`，然后运行：

```text
python skills/sim/ex001-tower-real2sim-replay/0.1.0/skill.py --verify
```

验证模式读取独立 Scene 的归档轨迹，核对三组共 50 个保存端点。它不需要 Isaac Sim、GPU 或真机连接。交互回放命令与验证边界见 [回放 Skill](skills/sim/ex001-tower-real2sim-replay/0.1.0/SKILL.md)。

## 研究案例与协作

[案例与素材索引](docs/CASES.md) · [65 号仿真资产清单](docs/assets/ex001-65-simulation.md) · [公开资产与脚本审查](docs/ASSET_AUDIT.md) · [静态站点源码](docs/site/index.html) · [Agent 指南](AGENTS.md)

运行边界：[平台矩阵](platforms/README.md) · [环境与依赖](environments/README.md) · [未迁入脚本分层盘点](docs/inventory/TRIAGE.md)。离线可验证入口：`python scripts/verify.py --scope offline`。

回放也是资产：[回放如何组织](docs/REPLAYS.md) · [65 号归档回放经验](experience/real2sim/ex001-tower-archive-replay.md)。

65 号仿真模型、场景、轨迹与回放数据已作为 [EX001 技术快照 Scene](scenes/sim/ex001-tower-65/1.0.0/SCENE.md) 公开。65、85 的运动学、定位、对齐、几何与倾倒脚本已按实验性 Skill 版本迁入；具体入口、来源与验证边界见 [Skill 目录](library/skills.md)。

同一路线的改动通过新版本发布。独立路线使用新 Skill ID，独立研究可使用 Fork。已有版本继续保留，由维护者审核 PR 并更新推荐版本。

CapSule 独立建设。早期仿真资产和方法参考了 Table-1000。自有代码采用 PolyForm Noncommercial 1.0.0，适用文档与媒体采用 CC BY-NC 4.0。第三方内容沿用其原始条款。[许可](LICENSE) · [来源](NOTICE)
