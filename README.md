<div align="center">

# CapSule

**Code-as-Policy Sim–Real Units with Loop-verified Evidence**

面向机器人研究与工程开发的可执行技能共享基石。

**从 0 开始，滚雪球构建机器人环境的原子基石。**

[在线站点](https://leftseinem.github.io/CapSule/) · [English](README.en.md) · [能力库](library/README.md) · [研发 SOP](docs/SOP.md) · [参与贡献](CONTRIBUTING.md)

[![CapSule 研发闭环](docs/figures/sop-zh.png)](docs/SOP.md)

</div>

## 从已有能力开始

| Skill | Scene | Experience |
| --- | --- | --- |
| 查找原语、局部技能、组合和任务脚本 | 查找可复用的仿真场景和真机布置 | 查看验证证据、迁移方法和适用范围 |
| [技能目录](library/skills.md) | [场景目录](library/scenes.md) | [经验目录](library/experience.md) |

### 可执行资产从哪里找

[使用与依赖指南](library/USAGE.md) · [全部 Skill 版本与依赖线索](library/skill-versions.md) · [Agent 指南](AGENTS.md)

Library 为代码资产提供两个互相关联的入口。已按能力登记并提供版本清单的代码放在 skills/，从 [Skill 目录](library/skills.md) 查找。基础设施脚本、实验实现、辅助工具和历史源码保存在 archive/source/，从 [全部源码索引](library/source-assets.md) 或 [基础设施源码分类](library/infrastructure-assets.md) 查找。脚本也是 Skill 的实现载体，一个 Skill 可以包含或引用多个脚本，源码索引会保留已建立的 Skill 关联。

使用者和 Agent 先查匹配的 Skill，读取指定版本的依赖、适用条件及验证记录。如果没有合适的 Skill，再按控制、运动、抓取、感知、标定、SDK、仿真和回放等用途查找基础设施源码，检查导入依赖、原模块上下文和现场参数后进行适配。当前 535 个不同源码摘要尚无直接 Skill 关联，分类标签为启发式检索线索，运行状态以对应证据为准。

### Skill 怎么设计

一个 Skill 版本围绕可复用的能力和调用入口封装，可以包含多个源码文件。L0–L4 从底层原语覆盖到系统编排。高层脚本按任务需要跨层组合，并锁定依赖的具体版本。仿真和真机分别登记实现与证据。[架构说明](docs/ARCHITECTURE.md) · [笔入笔筒调用树示意](docs/SKILL_TREE.md)

源码归档收录 728 条来源记录，按原始 SHA-256 去重得到 684 项源码资产。历史实现、诊断和辅助文件可从源码索引追溯，其中尚未直接关联 Skill 的源码另按用途分类，供检索与后续开发。[Skill 目录数据](library/catalog.json) · [源码资产索引](library/source-assets.md) · [基础设施源码分类](library/infrastructure-assets.md)

## 跑一个离线示例

    python skills/shared/pixel-error/1.0.0/example.py

`pixel-error@1.0.0` 的示例输入已通过离线验证。示例计算目标和夹爪之间的图像像素误差。[源码](skills/shared/pixel-error/1.0.0/skill.py) · [验证记录](skills/shared/pixel-error/1.0.0/evidence/validation.json)

### 复现 65 号归档回放

在 Python 3.12 环境安装 `pip install -r requirements-replay.txt`，然后运行：

```text
python skills/sim/ex001-tower-real2sim-replay/0.1.0/skill.py --verify
```

验证模式读取独立 Scene 的归档轨迹，核对三组共 50 个保存端点。它不需要 Isaac Sim、GPU 或真机连接。交互回放命令与验证边界见 [回放 Skill](skills/sim/ex001-tower-real2sim-replay/0.1.0/SKILL.md)。

## 研究案例与协作

[案例与素材索引](docs/CASES.md) · [65 号仿真资产清单](docs/assets/ex001-65-simulation.md) · [公开资产与脚本审查](docs/ASSET_AUDIT.md) · [静态站点源码](docs/site/index.html) · [Agent 指南](AGENTS.md)

运行边界：[平台矩阵](platforms/README.md) · [环境与依赖](environments/README.md) · [源码归档与检索](library/source-assets.md)。离线可验证入口：`python scripts/verify.py --scope offline`。

回放也是资产：[回放如何组织](docs/REPLAYS.md) · [65 号归档回放经验](experience/real2sim/ex001-tower-archive-replay.md)。

65 号仿真模型、场景、轨迹与回放数据已作为 [EX001 技术快照 Scene](scenes/sim/ex001-tower-65/1.0.0/SCENE.md) 公开。65、85 相关的运动学、定位、对齐、几何与倾倒实现已收录实验版本。实验版本的运行环境、依赖和已验证范围以各版本清单为准，原仿真宿主和真机端到端验证仍需单独记录。[Skill 目录](library/skills.md)

同一路线的改动通过新版本发布。独立路线使用新 Skill ID，独立研究可使用 Fork。已有版本继续保留，由维护者审核 PR 并更新推荐版本。

CapSule 独立建设。早期仿真资产和方法参考了 Table-1000。自有代码采用 PolyForm Noncommercial 1.0.0，适用文档与媒体采用 CC BY-NC 4.0。第三方内容沿用其原始条款。[许可](LICENSE) · [来源](NOTICE)

[完整交付汇报与验证边界](docs/DELIVERY.md)
