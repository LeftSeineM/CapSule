# CapSule Architecture

中文版本。English version is [ARCHITECTURE.en.md](ARCHITECTURE.en.md).

## Purpose

CapSule is a shared foundation for executable robot skills used in laboratory research and engineering. Its first responsibility is to make skills discoverable, callable, composable, versioned, and supported by evidence.

## Three asset families

### Skill

Every executable script belongs to Skill. A high-level task script is a Skill with a higher level. A low-level sensor or motion script is also a Skill with a lower level.

A Skill version contains its implementation, manifest, usage guide, examples, and evidence links.

### Scene

A Scene gives a Skill its operating context. A simulation Scene may include geometry, physics, robot configuration, initial states, and camera definitions. A real-world Scene may include workspace layout, calibration, device profile, object references, and observation evidence.

### Experience

Experience is Markdown knowledge connected to Skills and Scenes. It captures what happened, why a decision was made, how a transfer was adapted, and where the evidence ends.

## Simulation and real-world branches

```text
Skill
├── sim/
│   ├── low-level and planning skills
│   └── task skills
├── real/
│   ├── sensing and device skills
│   └── task skills
└── shared/
    ├── offline geometry
    ├── data processing
    └── validated utilities
```

Simulation and real-world branches may describe the same task with different implementations and different granularity. Experience links related branches. Table-1000 is an upstream reference for early simulation assets and methods, with source and license information recorded when reused.

## Levels and skill trees

CapSule uses L0 through L4 as a common vocabulary.

```text
L4 system or multi-task skill
└── L3 task skill
    ├── L2 composed skill
    │   ├── L1 local skill
    │   │   └── L0 primitive skill
    │   └── L1 local skill
    └── L2 composed skill
```

The tree is a call plan, not a required shape for every task. A task can call a L0 skill directly for one stage and a L2 or L3 skill for another stage. A finer boundary is useful when new observations change the next decision. A coarser boundary is useful when a continuous operation has one stable goal and one shared acceptance check.

Each node records entry conditions, inputs and reference frames, observation source, action interface, postconditions, failure state, dependency versions, and verification coverage.

## Capability selection

An Agent searches by goal, environment, platform, sensor, object, level, status, and tags. It opens the linked manifest and SKILL.md, checks entry conditions against the current scene, checks coverage and evidence, chooses the recommended version when conditions match, and records selected Skill IDs and versions in the parent Skill.

A selection report may be applicable, adaptation_required, inapplicable, or unknown. The report reflects declared conditions and evidence. Runtime state still requires an actual observation check.

## Version and Fork model

A published Skill, Scene, or Experience version is immutable. Updates create a new version directory. Forks support independent research, robot-specific development, and long-running experiments. A reusable result returns through a pull request.

## Public boundary

The repository is public. Commit public code, documentation, reusable examples, evidence summaries, and accessible resource links. Keep secrets, private network details, credentials, raw private logs, and unlicensed third-party assets outside the repository.
