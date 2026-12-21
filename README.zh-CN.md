# CapSule

## Code-as-Policy Sim–Real Units with Loop-verified Evidence

**CapSule 是面向机器人研究与工程开发的可执行技能共享基石。**

CapSule 让实验室成员及其 AI Agent 能够检索、调用、组合、验证和扩展机器人 Skill。Skill 是不同封装粒度的脚本和代码模块。Scene 提供可复用的物理和操作环境。Experience 记录技能何时有效、怎样迁移以及证据支持到哪里。

![CapSule 机器人技能研发 SOP](docs/figures/sop-zh.png)

英文首页见 [English README](README.en.md)。仓库入口页仍可从 [README.md](README.md) 进入。

65 号仿真模型、场景数据与回放证据已作为 [EX001 技术快照 Scene](scenes/sim/ex001-tower-65/1.0.0/SCENE.md) 公开；65、85 的第一批脚本已按实验性 Skill 迁入。详见 [Skill 目录](library/skills.md) 与 [资产清单](docs/assets/ex001-65-simulation.md)。

## 快速入口

| 需求 | 入口 |
| --- | --- |
| 浏览全部能力 | [Library](library/README.md) |
| 了解体系架构 | [架构说明](docs/ARCHITECTURE.md) |
| 查看研发 SOP | [SOP](docs/SOP.md) |
| 新增或升级 Skill | [贡献指南](CONTRIBUTING.md) |
| 让 Agent 读取仓库规则 | [AGENTS.md](AGENTS.md) |

## 三类基础资产

Skill 是唯一的可执行资产类型。它可以是底层脚本、局部操作、组合流程或完整任务。L0–L4 用于描述封装层次，具体任务可以按需要选择不同粒度。

Scene 描述 Skill 所处的仿真或真机环境，包括资产、标定、初态、设备配置和场景证据。

Experience 以 Markdown 保存经验，关联 Skill 和 Scene，记录观察、决策、失败原因、迁移条件和证据。

仿真 Skill 与真机 Skill 分别实现、分别验证。Table-1000 是早期仿真资产和操作方法迭代的重要来源，CapSule 保持自己的目录、入口、版本和协作规则。

## 版本和 Fork

已发布版本不可修改。修改通过新增版本完成，例如从 1.0.0 新建 1.1.0。独立研究、不同机器人路线或长期团队开发可以使用 Fork，成熟成果通过 PR 回到主仓库。

## 许可

CapSule 自有源码和 Skill 采用 PolyForm Noncommercial 1.0.0，文档与 Experience 在适用范围内采用 CC BY-NC 4.0。第三方代码、资产、模型和数据继续遵循各自原始许可。见 LICENSE 和 NOTICE。
