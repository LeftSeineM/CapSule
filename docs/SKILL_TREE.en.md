# Skill Tree Example

Chinese version: [SKILL_TREE.md](SKILL_TREE.md).

A higher-level Skill is a script that calls lower-level Skills. The tree records the call plan, selected versions, and state passed between nodes.

```text
place-pen-in-holder@1.0.0                    L3
├── grasp-visual-servo@1.1.0                 L2
│   ├── observe-wrist@1.0.0                  L0
│   ├── align-visual-servo@1.1.0             L1
│   └── test-lift@1.0.0                      L1
├── locate-holder@1.0.0                      L1
└── insert-pen@0.2.0                         L2
    ├── align-tip@0.2.0                      L1
    └── verify-insertion@0.1.0               L1
```

This tree illustrates how to decompose pen placement and pin versions. Before calling a node, check the catalog for its actual manifest, entry point, conditions, and evidence. The example input for `pixel-error@1.0.0` passed offline verification. The separately registered `ex001-tower-real2sim-replay@0.1.0` is `partial`, with offline verification of archived trajectory endpoints. Consult the evidence for each registered experimental version to see its runtime coverage. [Machine-readable catalog](../library/catalog.json) · [Verification status](../library/README.en.md#verification-status)

A task may use an L0 Skill directly for one stage, a complete L2 Skill for another, and a finer boundary where a new observation changes the next decision.
