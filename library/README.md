# CapSule Library 能力目录

中文版本。English version: [README.en.md](README.en.md)。

Library 面向研究者和 AI Agent，提供 Skill、Scene、Experience 和归档源码的检索入口。全量源码 Library 有 728 份来源记录、684 个原始摘要（44 个重复副本、724 份 Python 源码和 4 份说明占位页）。当前目录有 92 个 Skill。149 个源码摘要映射到 89 个 Skill ID，源文件别名与历史副本按哈希保持对应。其余来源仍可按路径、摘要和导入依赖检索。环境及 L0–L4 分布记录在 catalog.json。

## Skill 与基础设施脚本怎样对应

已登记的版本化能力包位于 skills/，通过 [Skill 目录](skills.md) 检索。基础设施脚本、实验实现、辅助工具和历史源码位于 archive/source/，通过 [全部源码索引](source-assets.md) 和 [用途分类](infrastructure-assets.md) 检索。脚本可以构成 Skill 的底层实现，一个 Skill 可以关联多个源文件，同一源文件也可以支持多个 Skill。已经建立的关联可在 source-assets.json 的 related_skills 字段反查。

当前 535 个不同源码摘要尚未直接关联 Skill，仍然纳入 Library。找到适用源码后，先读取摘要、imports、entrypoint、adaptation、verification、来源和许可信息，再核对原模块依赖、执行入口与目标环境。需要封装时保留来源并新增 Skill 版本及验证记录。分类采用启发式多标签，单个资产可以出现在多个类别中。

## 检索顺序

[使用与依赖指南](USAGE.md) 说明安装、源码适配、Agent 检索与当前外部依赖缺口。[全部 Skill 版本与依赖线索](skill-versions.md) 提供每个版本的入口、声明依赖、静态导入项、代码与证据链接，包含历史版本。[JSON](usage-index.json)

按目标、环境、平台、传感器、对象、层级、状态和标签检索。选择版本之前打开清单与说明，核对条件和证据；条件匹配时优先推荐版本，并在上层 Skill 中记录所选的精确版本。

## 目录文件

- [skills.md](skills.md)：Skill 名称、层级、环境、推荐版本、状态和入口。
- [scenes.md](scenes.md) 汇总 Scene 环境、范围、状态和入口，包含 65 号模型、场景与回放数据的技术快照。
- [experience.md](experience.md)：迁移经验、失败边界和关联证据。
- [catalog.json](catalog.json) 提供机器可读目录，可查 Skill 版本清单、环境和验证状态。
- [源码资产索引](source-assets.md) 和 [source-assets.json](source-assets.json) 提供来源路径、原始与公开文件摘要、导入依赖、关联 Skill 版本及适配提示。源码副本和版本快照都可按来源清单回查。
- [基础设施源码分类](infrastructure-assets.md) 按运动、抓取、感知、SDK、仿真、任务和回放等用途导航 535 个未直接关联 Skill 的不同源码摘要。分类为启发式检索线索，尚未逐项人工审核，也不代表可直接调用或已验证。可运行脚本重新生成分类页与 JSON。

## 调用树示例

```text
place-pen-in-holder@1.0.0
├── grasp-visual-servo@1.1.0
│   ├── observe-wrist@1.0.0
│   ├── align-visual-servo@1.1.0
│   └── test-lift@1.0.0
├── locate-holder@1.0.0
└── insert-pen@0.2.0
    ├── align-tip@0.2.0
    └── verify-insertion@0.1.0
```

调用树是设计示例，说明上层脚本如何组织和锁定依赖。实际任务可以采用不同形状，并混合使用不同层级。

## 验证状态

`pixel-error@1.0.0` 的示例输入已离线验证。`ex001-tower-real2sim-replay@0.1.0` 为 `partial`，离线核验覆盖三条归档轨迹的 50 个端点。`python scripts/verify.py --scope offline` 运行这两项检查。[像素误差验证记录](../skills/shared/pixel-error/1.0.0/evidence/validation.json) · [归档回放说明](../skills/sim/ex001-tower-real2sim-replay/0.1.0/SKILL.md)

`experimental` 表示实验版本。源码路径、入口符号或包结构的检查记录仅覆盖对应项目。原环境运行、真机执行和任务验收以各版本证据为准。`migration-target` 条目用于追踪待迁入能力。

`capsule search`、`capsule inspect`、`library.load` 等接口仍是规划，未实现前不作为可用命令。
