# Contributing to CapSule

中文版本。English version is [CONTRIBUTING.en.md](CONTRIBUTING.en.md).

CapSule accepts contributions through Forks and pull requests. The repository is public, while merging is reserved for designated maintainers.

## All executable work is a Skill

A Skill can be L0, L1, L2, L3, or L4 depending on its encapsulation boundary. L0 is a direct primitive. L1 is a local skill. L2 is a composed skill. L3 is a task-level skill. L4 coordinates multiple tasks or systems.

The labels describe packaging. A task may combine different levels when different stages need different observation and control granularity.

## Immutable versions

Published versions cannot be edited. Copy the source version into a new directory and record the source version in the manifest.

```text
skills/real/manipulation/grasp-visual-servo/
├── 1.0.0/
├── 1.1.0/
└── README.md
```

Use a new Skill ID when the technical route changes. Use a new version when the route stays the same and its implementation or coverage changes. Examples include grasp-geometric, grasp-visual-servo, and grasp-learned-policy.

## Required Skill files

```text
<skill-id>/
├── README.md
└── <version>/
    ├── skill.py
    ├── skill.yaml
    ├── SKILL.md
    ├── example.py
    └── evidence/
        └── validation.json
```

Tests are added when a Skill has offline behavior or a known regression that needs protection. Real-world evidence may link to an artifact index. Large videos and trajectories do not need to be committed with code.

## Minimal manifest

```yaml
id: grasp-visual-servo
version: 1.0.0
level: L2
environment: real
status: experimental
entrypoint: skill.py:run
description: Vision-guided grasping with local feedback.
platforms:
  - ex001
inputs:
  - target
  - arm
preconditions:
  - gripper_empty
  - target_visible
postconditions:
  - object_held
dependencies:
  - id: align-visual-servo
    version: 1.0.0
coverage:
  verified:
    - pen
  untested:
    - toothbrush
strengths:
  - local visual correction
limitations:
  - needs a valid wrist view
evidence:
  - evidence/validation.json
source:
  origin: laboratory experiment
  source_commit: null
  source_sha256: null
```

## Pull request checklist

- [ ] Searched the Library and reused related Skills where possible.
- [ ] Used a new Skill ID or a new immutable version.
- [ ] Recorded environment, level, conditions, outputs, dependencies, coverage, limitations, and evidence.
- [ ] Added a runnable example or command for the declared environment.
- [ ] Labeled simulation and real-world evidence separately.
- [ ] Kept secrets and private device information out of the repository.
- [ ] Updated the Library and linked relevant Scene or Experience.
- [ ] Kept the old version present and callable.

## Fork workflow

1. Fork https://github.com/efc-robot/CapSule.
2. Create a branch in the Fork.
3. Add or update a versioned Skill, Scene, or Experience.
4. Run offline checks.
5. Open a pull request to efc-robot/CapSule:main.
6. A designated maintainer reviews and merges it.
