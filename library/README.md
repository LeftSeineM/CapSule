# CapSule Library 能力目录

中文版本。English version: [README.en.md](README.en.md)。

Library 是面向研究者和 AI Agent 的公开目录，指向可执行 Skill、可复用 Scene 和 Experience。

## 检索顺序

按目标、环境、平台、传感器、对象、层级、状态和标签检索。选择版本之前打开清单与说明，核对条件和证据；条件匹配时优先推荐版本，并在上层 Skill 中记录所选的精确版本。

## 目录文件

- [skills.md](skills.md)：Skill 名称、层级、环境、推荐版本、状态和入口。
- [scenes.md](scenes.md)：Scene 环境、范围、状态和入口；65 号仿真资产正在整理，见 [EX001 仿真资产清单](../docs/assets/ex001-65-simulation.md)。
- [experience.md](experience.md)：迁移经验、失败边界和关联证据。
- [catalog.json](catalog.json)：机器可读目录。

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

目录中的状态分为已整理实现、实验版本和迁移目标。当前可运行的离线示例只有 `pixel-error@1.0.0`；标记为 `migration-target` 的条目仍在整理，不代表已经迁入代码。

`capsule search`、`capsule inspect`、`library.load` 等接口仍是规划，未实现前不作为可用命令。
