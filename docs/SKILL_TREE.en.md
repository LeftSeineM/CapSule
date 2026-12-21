# Skill Tree Example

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

This is a planning example. A task may use a L0 Skill directly for one stage, a complete L2 Skill for another, and a finer boundary where a new observation changes the next decision.
