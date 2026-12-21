# CapSule

## Code-as-Policy Sim–Real Units with Loop-verified Evidence

**CapSule is a shared foundation for executable robot skills.**

CapSule helps laboratory agents discover, call, compose, test, and extend robot skills across simulation and real-world systems. Skills are scripts and code modules at different levels of granularity. Scenes provide reusable physical and operational context. Experience records the evidence and decisions that explain when a skill works.

![CapSule robot skill development SOP](docs/figures/sop-en.png)

中文说明见 [中文首页](README.zh-CN.md)。

## Start here

| Need | Read |
| --- | --- |
| Browse all assets | [Library](library/README.md) |
| Understand the system | [Architecture](docs/ARCHITECTURE.md) |
| Follow the development loop | [SOP](docs/SOP.md) |
| Add or update a skill | [Contributing](CONTRIBUTING.md) |
| Give an agent repository rules | [AGENTS.md](AGENTS.md) |

## Core model

Skill is the only executable asset type. A skill may be a small script, a local operation, a composed procedure, or a complete task. L0–L4 describe its current encapsulation level. A task may choose a different decomposition at each stage.

Scene captures the environment in which a skill is developed or tested. Experience records observations, decisions, failure causes, transfer conditions, and evidence links.

Simulation and real-world skills have separate implementations and verification scope. Table-1000 is cited as an important source for early simulation assets and iteration history. CapSule keeps its own structure, entry points, versions, and contribution rules.

## Repository layout

skills/ executable skills · scenes/ scene assets · experience/ Markdown knowledge · library/ catalog · platforms/ adapters · docs/ rules and methods

Published versions are immutable. A change creates a new version such as 1.1.0. Use a Fork for independent research or a different robot route. Send reusable results back through a pull request.

## License

CapSule source and skills use PolyForm Noncommercial 1.0.0. Documentation and experience use CC BY-NC 4.0 where applicable. Third-party code, assets, models, and data retain their original licenses. See LICENSE and NOTICE.
