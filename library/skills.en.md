# Skill Index

English. 中文：[skills.md](skills.md).

| Skill ID | Environment | Level | Recommended | Status | Description | Entry |
| --- | --- | --- | --- | --- | --- | --- |
| `ex00165-align-worker` | real | L1 | 0.1.0 | experimental | Provides residual computation and a local alignment worker for measured planes. | [清单](../skills/real/ex00165-align-worker/0.1.0/SKILL.md) |
| `ex00185-offline-visual-servo-assessment` | real | L1 | 0.1.0 | experimental | Assesses saved wrist observations and reports missing motion prerequisites. | [清单](../skills/real/ex00185-offline-visual-servo-assessment/0.1.0/SKILL.md) |
| `liquid-state-audit` | shared | L1 | 0.1.0 | experimental | Compares recorded and read-back state fields and reports maximum absolute differences. | [清单](../skills/shared/liquid-state-audit/0.1.0/SKILL.md) |
| `pixel-error` | shared | L0 | 1.0.0 | experimental | Computes target and gripper image error without issuing motion. | [清单](../skills/shared/pixel-error/1.0.0/SKILL.md) |
| `pour-target-geometry` | shared | L1 | 0.1.0 | experimental | Computes bottle and TCP targets in a caller-selected reference frame. | [清单](../skills/shared/pour-target-geometry/0.1.0/SKILL.md) |
| `ray-pose-estimation` | shared | L0 | 0.1.0 | experimental | Estimates local geometric poses from pixel rays, triangulation and plane fitting. | [清单](../skills/shared/ray-pose-estimation/0.1.0/SKILL.md) |
| `slow-pour-pacing` | shared | L0 | 0.1.0 | experimental | Subdivides coarse joint targets for controlled pouring. | [清单](../skills/shared/slow-pour-pacing/0.1.0/SKILL.md) |
| `ex00165-kinematics-planning` | sim | L1 | 0.1.0 | experimental | Provides calibrated forward kinematics, inverse solving and arm path planning. | [清单](../skills/sim/ex00165-kinematics-planning/0.1.0/SKILL.md) |
| `ex00185-desktop-pour-round5` | sim | L3 | 0.5.0 | experimental | Source snapshot of the fifth desktop particle-pouring run. | [清单](../skills/sim/ex00185-desktop-pour-round5/0.5.0/SKILL.md) |
| `ex00185-particle-pour-audit` | sim | L1 | 0.1.0 | experimental | Classifies recorded particles and checks stable retention in a bowl. | [清单](../skills/sim/ex00185-particle-pour-audit/0.1.0/SKILL.md) |
| `robodojo-fold` | sim | L3 | 0.1.0 | experimental | Legacy garment-folding policy source snapshot for the original simulation runtime. | [清单](../skills/sim/robodojo-fold/0.1.0/SKILL.md) |
| `robodojo-liquid` | sim | L2 | 0.1.0 | experimental | Legacy liquid-semantic decision and segmented pouring source snapshot. | [清单](../skills/sim/robodojo-liquid/0.1.0/SKILL.md) |
| `ex001-tower-real2sim-replay` | sim | L2 | 0.1.0 | partial | Replays archived EX001 65 trajectories from the separate Scene with endpoint verification | [Spec](../skills/sim/ex001-tower-real2sim-replay/0.1.0/SKILL.md) |
| `observe-wrist` | real | L0 | pending | migration-target | Migration target | none |
| `align-visual-servo` | real | L1 | pending | migration-target | Migration target | none |
| `test-lift` | real | L1 | pending | migration-target | Migration target | none |
| `grasp-geometric` | sim | L2 | pending | migration-target | Migration target | none |
| `grasp-visual-servo` | real | L2 | pending | migration-target | Migration target | none |
| `place-pen-in-holder` | real | L3 | pending | migration-target | Migration target | none |
| `pour-particles` | sim | L3 | pending | migration-target | Migration target | none |

`pixel-error@1.0.0` has verified offline coverage. `ex001-tower-real2sim-replay@0.1.0` has passed the recorded archive endpoint verification. New experimental Skills preserve provenance, entrypoints and limitations. Versions with `runtime_verified: false` have not passed complete offline or hardware acceptance. `migration-target` rows state only planned scope.
