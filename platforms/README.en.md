# Platforms and runtime boundaries

Chinese: [README.md](README.md).

Skills depend on their execution platform. The repository separates calling code, external runtime dependencies and assumptions about physical setup.

| Platform | Current material | Status |
| --- | --- | --- |
| `x2robot-ex001` | EX001 with G gripper; 65 SDK session, readback and guarded motion sources; 85 hardware sources | Experimental; vendor SDK not redistributed and hardware not connected by this audit |
| `isaac-sim-lab` | EX001 models, scene, tracks and Isaac Sim replay sources | External host; not installed or rerun in the current audit |
| `robodojo-worker` | Garment folding, liquid, tower, mahjong, bowls, bottles, egg and toast sources | External host runtime and data required |
| Offline CPU | MuJoCo archive replay and pure geometry/state calculations | `offline-replay` verified; other checks vary by Skill |

See [runtime-matrix.yaml](runtime-matrix.yaml) for the full matrix and `environments/` for dependency information.

Vendor SDK protection, emergency stop and session limits remain unchanged. Source availability, successful import, offline calculation, read-only hardware checks and actual motion acceptance are distinct statuses.
