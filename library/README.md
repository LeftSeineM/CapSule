# CapSule Library

中文版本。English version is [README.en.md](README.en.md).

This is the public index for people and AI agents. It points to executable Skills, Scenes, and Experience.

## Search order

Search by goal, environment, platform, sensor, object, level, status, and tags. Open the manifest before selecting a version. Use the recommended version when conditions match. Record the selected version in the parent Skill.

## Index files

- [skills.md](skills.md) lists Skill names, levels, environments, recommended versions, and entry links. English index: [skills.en.md](skills.en.md).
- [scenes.md](scenes.md) lists Scene environments and evidence. English index: [scenes.en.md](scenes.en.md).
- [experience.md](experience.md) lists transfer notes and decisions. English index: [experience.en.md](experience.en.md).
- [catalog.json](catalog.json) is machine-readable.

## Skill tree example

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

The tree is explicit dependency and call structure. A real task can use a different shape and a different mix of levels.

A selection may be applicable, adaptation_required, inapplicable, or unknown. These labels summarize the manifest and evidence. The task still needs a runtime check.
