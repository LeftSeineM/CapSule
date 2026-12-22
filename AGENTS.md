# CapSule Agent 工作规范

中文版本。English version: [AGENTS.en.md](AGENTS.en.md)。

CapSule 是面向机器人研究的可执行技能共享基石。仿真与真机的实现分别记录，并通过 Scene 和 Experience 建立关联。

## 修改前

先阅读 [仓库入口](README.md)、[Library](library/README.md)、[使用与依赖指南](library/USAGE.md)、[架构文档](docs/ARCHITECTURE.md) 与 [贡献规范](CONTRIBUTING.md)。新增 Skill 之前检索目录，确认是否已有相同技术路线的实现或可复用版本。

从 [全部版本与依赖索引](library/skill-versions.md) 查找入口、清单、说明和证据，机器可读入口为 [usage-index.json](library/usage-index.json)。基础设施脚本与历史实现从 [全部源码](library/source-assets.md)、[用途分类](library/infrastructure-assets.md) 及 [source-assets.json](library/source-assets.json) 检索。按声明依赖、静态 imports、原模块上下文和目标环境准备适配，验证状态以证据为准。

## 资产规则

- Skill 封装可复用的可执行能力，完整任务脚本也可以成为 Skill。基础设施脚本、实验实现和历史源码通过源码 Library 保留，并按实际调用边界逐步封装。
- L0–L4 描述当前封装层次。各任务按观测和控制需求选择分解方式。
- 每个版本记录环境、平台、输入、进入条件、退出条件、失败反馈、覆盖范围、优点、限制与证据。
- 已发布版本保持不可变。修改时建立新版本目录，并精确锁定依赖版本。
- 不同技术路线使用独立 Skill ID，例如 `grasp-geometric` 与 `grasp-visual-servo`。
- 仿真结果只作为仿真证据。真机证据单独登记，未验证的能力保持待验证标记。

## 贡献顺序

检索、阅读说明、核对条件、实现、验证、更新文档，再提交 PR。独立研究先在 Fork 中开展。真机执行必须遵守设备现场规程与批准的执行入口。

公开仓库不包含凭据、内部地址、设备密钥、原始私有日志、未取得再分发许可的第三方资产，以及尚未落实权利归属的模型文件。
