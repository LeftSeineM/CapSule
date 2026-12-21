<div align="center">

# CapSule

**Code-as-Policy Sim–Real Units with Loop-verified Evidence**

A shared foundation for executable robot skills in research and engineering.

[中文](README.md) · [Library](library/README.en.md) · [R&D workflow](docs/SOP.en.md) · [Contribute](CONTRIBUTING.en.md)

[![CapSule development loop](docs/figures/sop-en.png)](docs/SOP.en.md)

</div>

| Skill | Scene | Experience |
| --- | --- | --- |
| [Browse primitives and composed skills](library/skills.en.md) | [Find reusable setups](library/scenes.en.md) | [Read transfer and evidence notes](library/experience.en.md) |

CapSule tracks implementations and evidence separately for simulation and hardware. Higher-level Skills compose version-pinned subskills across levels. See the [architecture](docs/ARCHITECTURE.en.md) and [illustrative call tree](docs/SKILL_TREE.en.md).

## Run an offline example

    python skills/shared/pixel-error/1.0.0/example.py

This example computes the pixel offset between a target and a gripper. [Source](skills/shared/pixel-error/1.0.0/skill.py) · [Evidence](skills/shared/pixel-error/1.0.0/evidence/validation.json). Entries marked as migration targets are still being prepared.

## Cases and collaboration

[Case and media index](docs/CASES.md) · [Static site source](docs/site/index.html) · [Agent guide](AGENTS.en.md)

Use a new version within an existing technical route and a new Skill ID for a distinct route. Use a fork for independent studies. Maintainers review pull requests and update recommendations while preserving published versions.

CapSule is independent. Early simulation assets and methods drew on Table-1000. Original code uses PolyForm Noncommercial 1.0.0, with CC BY-NC 4.0 for applicable documents and media. Third-party material retains its terms. [License](LICENSE) · [Attribution](NOTICE)
