# 分层技能与调用树示例

中文版本。English version: [SKILL_TREE.en.md](SKILL_TREE.en.md)。

高层 Skill 是调用低层 Skill 的脚本。调用树记录调用计划、选定版本与节点之间传递的状态。它帮助 Agent 判断哪里复用完整能力，哪里需要展开。

## 笔入笔筒示例

```text
place-pen-in-holder@1.0.0                    L3
├── grasp-visual-servo@1.1.0                 L2
│   ├── observe-wrist@1.0.0                  L0
│   ├── align-visual-servo@1.1.0             L1
│   │   └── pixel-error@1.0.0                L0
│   └── test-lift@1.0.0                      L1
├── locate-holder@1.0.0                      L1
└── insert-pen@0.2.0                         L2
    ├── align-tip@0.2.0                      L1
    └── verify-insertion@0.1.0               L1
```

这棵树演示笔入笔筒如何拆解和锁定版本。节点和依赖用来说明设计，实际调用以前请按目录核对每个节点的版本清单、入口、条件与证据。树中的 `pixel-error@1.0.0` 已通过示例输入的离线验证。另有 `ex001-tower-real2sim-replay@0.1.0` 可离线核验归档轨迹端点，状态为 `partial`。已登记的实验版本以对应证据说明运行范围。[机器可读目录](../library/catalog.json) · [验证状态说明](../library/README.md#验证状态)

任务可以在一个阶段直接调用 L0，在另一个阶段调用完整的 L2，在观测改变下一步动作的地方保留 L1 边界。层级描述当前封装，同一任务允许混合使用。
