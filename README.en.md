<div align="center">

# CapSule

**Code-as-Policy Sim–Real Units with Loop-verified Evidence**

A shared foundation for executable robot skills in research and engineering.

[Live website](https://leftseinem.github.io/CapSule/) · [中文](README.md) · [Library](library/README.en.md) · [R&D workflow](docs/SOP.en.md) · [Contribute](CONTRIBUTING.en.md)

[![CapSule development loop](docs/figures/sop-en.png)](docs/SOP.en.md)

</div>

| Skill | Scene | Experience |
| --- | --- | --- |
| [Browse primitives and composed skills](library/skills.en.md) | [Find reusable setups](library/scenes.en.md) | [Read transfer and evidence notes](library/experience.en.md) |

CapSule tracks implementations and evidence separately for simulation and hardware. Higher-level Skills compose version-pinned subskills across levels. See the [architecture](docs/ARCHITECTURE.en.md) and [illustrative call tree](docs/SKILL_TREE.en.md).

## Run an offline example

    python skills/shared/pixel-error/1.0.0/example.py

This example computes the pixel offset between a target and a gripper. [Source](skills/shared/pixel-error/1.0.0/skill.py) · [Evidence](skills/shared/pixel-error/1.0.0/evidence/validation.json). Entries marked as migration targets are still being prepared.

### Reproduce the 65 archive replay

In Python 3.12, install `pip install -r requirements-replay.txt`, then run:

```text
python skills/sim/ex001-tower-real2sim-replay/0.1.0/skill.py --verify
```

Verification reads archived trajectories from the separate Scene and checks 50 saved endpoints across three tracks. It needs no Isaac Sim, GPU or robot connection. Interactive commands and limits are in the [replay Skill](skills/sim/ex001-tower-real2sim-replay/0.1.0/SKILL.md).

## Cases and collaboration

[Case and media index](docs/CASES.en.md) · [EX001 65 simulation asset inventory](docs/assets/ex001-65-simulation.en.md) · [Asset and code audit](docs/ASSET_AUDIT.md) · [Static site source](docs/site/index.html) · [Agent guide](AGENTS.en.md)

Runtime boundaries: [platform matrix](platforms/README.en.md) · [environments](environments/README.en.md) · [unregistered script triage](docs/inventory/TRIAGE.md). Offline check: `python scripts/verify.py --scope offline`.

The 65 models, scenes, trajectories and replay data are public as an [EX001 technical snapshot Scene](scenes/sim/ex001-tower-65/1.0.0/SCENE.en.md). Executable 65 and 85 kinematics, localization, alignment, geometry and pouring sources are organized as experimental Skill versions. See the [Skill index](library/skills.en.md) for entrypoints, provenance and validation limits.

Use a new version within an existing technical route and a new Skill ID for a distinct route. Use a fork for independent studies. Maintainers review pull requests and update recommendations while preserving published versions.

CapSule is independent. Early simulation assets and methods drew on Table-1000. Original code uses PolyForm Noncommercial 1.0.0, with CC BY-NC 4.0 for applicable documents and media. Third-party material retains its terms. [License](LICENSE) · [Attribution](NOTICE)
