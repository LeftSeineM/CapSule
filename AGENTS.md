# CapSule Agent Instructions

中文版本。English version is [AGENTS.en.md](AGENTS.en.md).

CapSule is a shared foundation for executable robot skills. Keep simulation and real-world implementations separate, and link them through scenes and experience records.

Before changing files, read README.md, library/README.md, docs/ARCHITECTURE.md, and CONTRIBUTING.md. Search the Library before adding a skill. Check whether the requested capability already exists under another implementation name or version.

Every executable contribution is a Skill, including a complete task script. Use L0–L4 as a description field. Do not force every task into the same decomposition. Record environment, platform, inputs, preconditions, postconditions, failure output, coverage, strengths, limitations, and evidence.

Published versions are immutable. Create a new version directory for changes. Give different technical routes distinct Skill IDs, such as grasp-geometric and grasp-visual-servo.

Do not claim real-world success from simulation evidence. Keep credentials, private addresses, device secrets, raw private logs, and unlicensed third-party assets out of this public repository.

Search, inspect, plan, implement, validate, document, and open a pull request. Use a Fork for independent work.
