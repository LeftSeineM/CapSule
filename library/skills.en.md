# Skill Index

English. 中文：[skills.md](skills.md).

| Skill ID | Environment | Level | Version | Status | Description | Entry |
| --- | --- | --- | --- | --- | --- | --- |
| `ex00165-align-worker` | real | L1 | 0.1.0 | experimental | 在给定目标与观测上运行残差计算和局部对齐工作单元。 | [清单](../skills/real/ex00165-align-worker/0.1.0/SKILL.md) |
| `ex00165-vendor-control-motion` | real | L2 | 0.1.0 | experimental | EX001 65 reviewed session manager and motion dispatch sources covering SDK mode, joint and end pose requests, lift, head, gripper, home, stop and postconditions. | [清单](../skills/real/ex00165-vendor-control-motion/0.1.0/SKILL.md) |
| `ex00165-vendor-sdk-service` | real | L2 | 0.1.0 | experimental | EX001 65 single-owner vendor SDK service for staged observation, state readback, gripper and trajectory feedback, and recording. | [清单](../skills/real/ex00165-vendor-sdk-service/0.1.0/SKILL.md) |
| `ex00185-desktop-scan-toolkit` | real | L2 | 0.1.0 | experimental | EX001 85 desktop scanning and manipulation sources covering geometry, wrist fitting, approach, clearance, grip/open loops and observations. Network and credential helpers are filtered out. | [清单](../skills/real/ex00185-desktop-scan-toolkit/0.1.0/SKILL.md) |
| `ex00185-offline-visual-servo-assessment` | real | L1 | 0.1.0 | experimental | 读取已保存的标签、事件与标定，计算腕部图像误差和动作能力边界。 | [清单](../skills/real/ex00185-offline-visual-servo-assessment/0.1.0/SKILL.md) |
| `ex00185-particle-pour-baseline` | real | L3 | 0.1.0 | experimental | Real-world EX001 85 particle-pour sources covering tilt/IK inspection, descend planning and timeline rendering. Network and credential helpers are filtered out. | [清单](../skills/real/ex00185-particle-pour-baseline/0.1.0/SKILL.md) |
| `liquid-state-audit` | shared | L1 | 0.1.0 | experimental | 核查记录与回读的刚体、关节和液体粒子字段并返回最大绝对偏差。 | [清单](../skills/shared/liquid-state-audit/0.1.0/SKILL.md) |
| `pixel-error` | shared | L0 | 1.0.0 | verified | Compute image-space error between a target and gripper center. | [清单](../skills/shared/pixel-error/1.0.0/SKILL.md) |
| `pour-target-geometry` | shared | L1 | 0.1.0 | experimental | 在调用者坐标系中根据观测瓶姿、腕部估计和目标碗位姿计算倾倒瓶身与 TCP 目标。 | [清单](../skills/shared/pour-target-geometry/0.1.0/SKILL.md) |
| `ray-pose-estimation` | shared | L0 | 0.1.0 | experimental | 从像素射线、三角化和平面拟合估计局部几何位姿。 | [清单](../skills/shared/ray-pose-estimation/0.1.0/SKILL.md) |
| `slow-pour-pacing` | shared | L0 | 0.1.0 | experimental | 把粗粒度倾倒目标关节序列细分为受控的小步命令并保留收尾段。 | [清单](../skills/shared/slow-pour-pacing/0.1.0/SKILL.md) |
| `ex001-tower-real2sim-replay` | sim | L2 | 0.1.0 | partial | Replay the archived EX001 65 MuJoCo trajectories from the separately versioned Scene. | [清单](../skills/sim/ex001-tower-real2sim-replay/0.1.0/SKILL.md) |
| `ex00165-kinematics-planning` | sim | L1 | 0.1.0 | experimental | 基于标定提供正运动学、逆解、抓取坐标系和手臂路径规划。 | [清单](../skills/sim/ex00165-kinematics-planning/0.1.0/SKILL.md) |
| `ex00185-desktop-pour-round5` | sim | L3 | 0.5.0 | experimental | 第五轮颗粒倾倒的操作与控制脚本来源，包含侧抓、右臂让位、向右倾倒、回正和释放流程。 | [清单](../skills/sim/ex00185-desktop-pour-round5/0.5.0/SKILL.md) |
| `ex00185-particle-pour-audit` | sim | L1 | 0.1.0 | experimental | 对 PhysX 粒子样本分类瓶内、碗内与碗外颗粒，核对方向估计和入碗持续留存。 | [清单](../skills/sim/ex00185-particle-pour-audit/0.1.0/SKILL.md) |
| `robodojo-bottles` | sim | L2 | 0.1.0 | experimental | Simulation bottle pickup, handover, carry and placement sources for the declared original scenario. | [清单](../skills/sim/robodojo-bottles/0.1.0/SKILL.md) |
| `robodojo-bowls` | sim | L3 | 0.1.0 | experimental | Simulation bowl-stacking route preserving approach, rim frames, ordering, release and native-adapter sources. | [清单](../skills/sim/robodojo-bowls/0.1.0/SKILL.md) |
| `robodojo-egg` | sim | L2 | 0.1.0 | experimental | Native placement motion and planning source for the original egg scenario. | [清单](../skills/sim/robodojo-egg/0.1.0/SKILL.md) |
| `robodojo-fold` | sim | L3 | 0.1.0 | experimental | 旧仿真叠衣服策略的局部接触、折边与收尾来源。 | [清单](../skills/sim/robodojo-fold/0.1.0/SKILL.md) |
| `robodojo-liquid` | sim | L2 | 0.1.0 | experimental | 旧仿真倒液体技能的语义决策与分段倾倒来源。 | [清单](../skills/sim/robodojo-liquid/0.1.0/SKILL.md) |
| `robodojo-mahjong` | sim | L3 | 0.1.0 | experimental | Simulation mahjong route preserving push, pickup, handover, placement, continuity and frozen prior data. | [清单](../skills/sim/robodojo-mahjong/0.1.0/SKILL.md) |
| `robodojo-toast` | sim | L2 | 0.1.0 | experimental | Screened trajectory validation and execution source for the original toast task. | [清单](../skills/sim/robodojo-toast/0.1.0/SKILL.md) |
| `robodojo-tower` | sim | L3 | 0.1.0 | experimental | Simulation tower route preserving pickup, carry, support release, withdrawal, paired motion, planner and contract modules. | [清单](../skills/sim/robodojo-tower/0.1.0/SKILL.md) |
| `observe-wrist` | real | L0 | pending | migration-target | Migration target | none |
| `align-visual-servo` | real | L1 | pending | migration-target | Migration target | none |
| `test-lift` | real | L1 | pending | migration-target | Migration target | none |
| `grasp-geometric` | sim | L2 | pending | migration-target | Migration target | none |
| `grasp-visual-servo` | real | L2 | pending | migration-target | Migration target | none |
| `place-pen-in-holder` | real | L3 | pending | migration-target | Migration target | none |
| `pour-particles` | sim | L3 | pending | migration-target | Migration target | none |

Verified scopes: `pixel-error@1.0.0` offline calculation and `ex001-tower-real2sim-replay@0.1.0` archived endpoints. Other versions are experimental, with `runtime_verified: false`.
