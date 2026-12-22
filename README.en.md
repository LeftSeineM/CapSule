<div align="center">

# CapSule

**Code-as-Policy Sim–Real Units with Loop-verified Evidence**

A shared foundation for executable robot skills in research and engineering.

**Start from zero and grow the atomic foundations of a robot environment, one experiment at a time.**

[Delivery report and verified coverage](docs/DELIVERY.en.md)

[Live website](https://leftseinem.github.io/CapSule/) · [中文](README.md) · [Library](library/README.en.md) · [R&D workflow](docs/SOP.en.md) · [Contribute](CONTRIBUTING.en.md)

[![CapSule development loop](docs/figures/sop-en.png)](docs/SOP.en.md)

</div>

| Skill | Scene | Experience |
| --- | --- | --- |
| [Browse primitives and composed skills](library/skills.en.md) | [Find reusable setups](library/scenes.en.md) | [Read transfer and evidence notes](library/experience.en.md) |

## Where to find executable assets

[Usage and dependency guide](library/USAGE.en.md) · [All Skill versions and dependency clues](library/skill-versions.en.md) · [Agent guide](AGENTS.en.md)

The Library provides two connected entry points for code assets. Versioned capability packages live under skills/ and are listed in the [Skill index](library/skills.en.md). Infrastructure scripts, experimental implementations, helpers, and historical sources live under archive/source/ and are discoverable through the [full source index](library/source-assets.en.md) and [infrastructure categories](library/infrastructure-assets.en.md). Scripts implement Skills. A Skill may contain or reference multiple scripts, and the source index preserves established Skill associations.

Users and agents should first look for a matching Skill and read its version-specific dependencies, preconditions, and evidence. When further implementation is needed, browse infrastructure sources by control, motion, grasping, perception, calibration, SDK, simulation, or replay. Inspect imports, original module context, and site parameters before adapting a source. Currently 535 unique source digests have no direct Skill association. Category labels are heuristic discovery aids, and runtime acceptance follows the recorded evidence.

## How Skills are designed

Each Skill version packages a reusable capability behind a callable entry point and may include several source files. L0–L4 span primitives through system orchestration. Higher-level scripts compose Skills across levels as the task requires and pin exact dependency versions. Simulation and hardware have separate implementations and evidence. [Architecture](docs/ARCHITECTURE.en.md) · [Illustrative pen placement call tree](docs/SKILL_TREE.en.md)

The archive indexes 728 source records representing 684 unique source assets by original SHA-256. Historical implementations, diagnostics, and helpers remain searchable. Sources without a direct Skill association are grouped by likely use for discovery and follow-up development. [Skill catalog data](library/catalog.json) · [Source asset index](library/source-assets.en.md) · [Infrastructure source categories](library/infrastructure-assets.en.md)

## Run an offline example

    python skills/shared/pixel-error/1.0.0/example.py

The example input for `pixel-error@1.0.0` passed offline verification. It computes the pixel offset between a target and a gripper. [Source](skills/shared/pixel-error/1.0.0/skill.py) · [Evidence](skills/shared/pixel-error/1.0.0/evidence/validation.json)

### Reproduce the 65 archive replay

In Python 3.12, install `pip install -r requirements-replay.txt`, then run:

```text
python skills/sim/ex001-tower-real2sim-replay/0.1.0/skill.py --verify
```

Verification reads archived trajectories from the separate Scene and checks 50 saved endpoints across three tracks. It needs no Isaac Sim, GPU or robot connection. Interactive commands and limits are in the [replay Skill](skills/sim/ex001-tower-real2sim-replay/0.1.0/SKILL.md).

## Cases and collaboration

[Case and media index](docs/CASES.en.md) · [EX001 65 simulation asset inventory](docs/assets/ex001-65-simulation.en.md) · [Asset and code audit](docs/ASSET_AUDIT.md) · [Static site source](docs/site/index.html) · [Agent guide](AGENTS.en.md)

Runtime boundaries: [platform matrix](platforms/README.en.md) · [environments](environments/README.en.md) · [searchable source archive](library/source-assets.en.md). Offline check: `python scripts/verify.py --scope offline`.

The 65 models, scenes, trajectories and replay data are public as an [EX001 technical snapshot Scene](scenes/sim/ex001-tower-65/1.0.0/SCENE.en.md). The Library includes experimental versions for 65 and 85 kinematics, localization, alignment, geometry, and pouring. Each manifest defines the required runtime, dependencies, and verification scope. End-to-end verification on the original simulator or hardware requires separate evidence. [Skill index](library/skills.en.md)

Use a new version within an existing technical route and a new Skill ID for a distinct route. Use a fork for independent studies. Maintainers review pull requests and update recommendations while preserving published versions.

CapSule is independent. Early simulation assets and methods drew on Table-1000. Original code uses PolyForm Noncommercial 1.0.0, with CC BY-NC 4.0 for applicable documents and media. Third-party material retains its terms. [License](LICENSE) · [Attribution](NOTICE)
