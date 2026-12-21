# EX001 65 Tower Archive Replay Findings

Chinese: [ex001-tower-archive-replay.md](ex001-tower-archive-replay.md).

The offline replay loaded Scene `ex001-tower-65-sim@1.0.0` and checked all saved endpoints on three tracks. The exact result and command live in `skills/sim/ex001-tower-real2sim-replay/0.1.0/evidence/validation.json`. There are 50 saved endpoints in total.

MuJoCo replay is kinematic. Contact, grasping and lift claims come from separate Isaac Sim comparisons. The interactive viewer and original Isaac host were not rerun in this audit. This Experience links only to the stated Skill and Scene versions; changed inputs require a new Scene version and changed interpretation or interface requires a new Skill version or Experience entry.
