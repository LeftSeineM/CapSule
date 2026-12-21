# CapSule Architecture

CapSule is a shared foundation for executable robot Skills. Skill is the executable unit. Scene provides the operating context. Experience records decisions, failures, transfer conditions, and evidence.

Simulation and real-world Skills have separate implementations and verification scope. Shared utilities are admitted only when their platform independence is documented. Table-1000 is an upstream reference for early simulation assets and methods.

CapSule uses L0 through L4 as a common vocabulary. The levels describe packaging, and each task may choose a different decomposition.

A higher-level Skill is a script that calls lower-level Skills. Each node records entry conditions, inputs, observation source, action interface, postconditions, failure state, dependency versions, and verification coverage.

An Agent searches the Library, reads the manifest and Skill guide, checks the Scene and current state, checks coverage and evidence, chooses a recommended version, and records exact dependency versions in its parent Skill.

Published versions are immutable. Forks support independent research and robot-specific development. Reusable results return through pull requests.
