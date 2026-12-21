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

这里是规划和接口示意。当前仓库第一个可运行示例是 `pixel-error@1.0.0`，其余节点在源码和证据迁入后才成为可调用能力。

任务可以在一个阶段直接调用 L0，在另一个阶段调用完整的 L2，在观测改变下一步动作的地方保留 L1 边界。层级描述当前封装，同一任务允许混合使用。
