# CapSule Architecture

Chinese version: [ARCHITECTURE.md](ARCHITECTURE.md).

CapSule is a shared foundation for executable robot Skills. A Skill is the executable unit of a registered capability. A version can package several files behind one callable boundary and provides a manifest, entry point, usage guide, and evidence. Scene provides models, configuration, calibration, and replay data. Experience records decisions, failures, transfer conditions, and evidence.

Replay executables are Skills, replay inputs are Scene assets, and interpretations are Experience. Historical scripts, diagnostics, tests, and helpers are discoverable through the source index alongside their related capabilities. [Replay assets](REPLAYS.en.md) · [Source asset index](../library/source-assets.en.md)

Simulation and real-world Skills have separate implementations and evidence. Shared utilities document their platform assumptions. Table-1000 is an upstream reference for early simulation assets and methods. The 65 technical snapshot includes models, scene data, and trajectories. Archived trajectory endpoints can be checked offline, while Isaac Sim dynamics and hardware runs have separate evidence requirements. [EX001 simulation assets](assets/ex001-65-simulation.en.md) · [Catalog and verification scope](../library/README.en.md)

CapSule uses L0 through L4 as a common vocabulary. The levels describe packaging, and each task may choose a different decomposition.

A higher-level Skill is a script that calls lower-level Skills. Each node records entry conditions, inputs, observation source, action interface, postconditions, failure state, dependency versions, and verification coverage.

An Agent searches the Library, reads the manifest and Skill guide, checks the Scene and current state, checks coverage and evidence, chooses a recommended version, and records exact dependency versions in its parent Skill.

Published versions are immutable. Forks support independent research and robot-specific development. Reusable results return through pull requests.
