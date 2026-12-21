# Skill tree example

## Why the tree exists

A higher-level Skill is a script that calls lower-level Skills. The tree records the actual call plan, selected versions, and the state passed between nodes. It gives an Agent a way to decide where to reuse a complete operation and where to expand a stage.

## Pen placement example

```text
place-pen-in-holder@1.0.0                    L3
├── grasp-visual-servo@1.0.0                 L2
│   ├── observe-wrist@1.0.0                  L0
│   ├── align-visual-servo@1.0.0             L1
│   │   └── pixel-error@1.0.0                L0
│   └── test-lift@1.0.0                      L1
├── locate-holder@1.0.0                      L1
└── insert-pen@0.2.0                         L2
    ├── align-tip@0.2.0                      L1
    └── verify-insertion@0.1.0               L1
```

This is a planning example. The only runnable Skill currently migrated in this repository is pixel-error. The other nodes become callable after their source and evidence are migrated.

A task may use the L0 pixel-error Skill directly, call a complete L2 Skill for another stage, and keep a L1 boundary where a new observation changes the next decision. The level labels describe the selected packaging for this task.
