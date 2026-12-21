# EX001 Dual-Arm 65 Simulation Asset Inventory

中文版本：[ex001-65-simulation.md](ex001-65-simulation.md)。

## Current status

The internal archive contains verified material for the 65 simulation setup. This document records what exists and its public status. The public repository currently publishes this inventory and explanation. It has not yet released the models, physical scene, or replay bundle as a runnable Scene version.

## Verified components

| Asset family | Located material | Purpose |
| --- | --- | --- |
| Robot model | EX001 dual arms and G gripper URDF/USD, including 12 arm joints and 4 finger joints | Arms, gripper, joint limits, collision and actuation |
| Scene model | Fixed lift-column mounts, table, whiteboard, wall, eight movable blocks, head and wrist cameras | Tower-building environment |
| Physics and task | 4 ms physics step, contact-based object manipulation, dynamic blocks, lift, carry, placement, support checks and retreat | Simulation and real-world task correspondence |
| Calibration and kinematics | Joint zeros, base poses, head and wrist intrinsics and extrinsics, depth parameters, TCP, kinematic chains, limits and object dimensions | Kinematic solving, trajectory replay, projection and Real2Sim alignment |
| Control and planning | Inverse kinematics, synchronized dual-arm trajectories, Cartesian path densification, joint-branch and spacing checks, lift and placement scripts | Reference implementations for Skills |
| Scene and replay bundle | 23,939,585-byte archive containing a MuJoCo scene, three historical tracks, Isaac Sim replay scripts and configuration, calibration, observations and checksums | Offline inspection and Real2Sim research |
| Gripper model bundle | 6,310,465-byte archive containing `ex65.usd`, `ex65.urdf`, and geometry, physics, sensor and robot configuration | Model composition and migration |

The MuJoCo portion is kinematic replay driven by archived trajectories. Grasping, lift and release behavior are separately checked in Isaac Sim physics. These are different levels of evidence.

## Modeling scope

The robot is mounted on a calibrated fixed lift column. Each arm has six revolute joints and each gripper has two actuated fingers. The 0.50 m fixed lift position is used for the simulation mounting pose.

The Isaac Sim scene contains head and wrist views, eight movable blocks and static workbench structures. Perception includes depth reprojection, table and top-surface estimation, orientation and size fitting, and color and depth cues. Appearance, lighting, friction and control gains approximate the real condition. Cable geometry is not modeled in full.

Real2Sim replay uses historical action endpoints and joint paths. Intermediate states are interpolated or estimated. It supports comparisons of sensing, projection and motion consistency. It does not by itself prove full dynamics equivalence or physical grasping success.

## Original archive checksums

| Archive | Bytes | SHA-256 |
| --- | ---: | --- |
| `65_Real2Sim_复现包.zip` | 23,939,585 | `163531EBAAA670DA33490CCCADDCBDFEFA2FF13DC7725EBE091D8433D19429A3` |
| `EX001_G型夹爪_USD.tgz` | 6,310,465 | `2394BB7406B892F2169B6EF7D45F7BB0EDECFD6CBFBED4C240F7794A349750EF` |

These hashes identify the original internal archives. The public repository does not distribute those binary bundles.

## Publication decision

Raw documentation and resources contain internal compute metadata, historical workspace references and model author metadata. The robot and gripper USD also contain third-party model resources whose redistribution terms still need confirmation. Copying raw archives into a public repository would breach the privacy and third-party rights rules.

The planned public Scene belongs in `scenes/sim/ex001-tower-65/1.0.0/`. It will include the robot and scene description, redistributable assets, sanitized configuration, entrypoints, examples and evidence. It remains a migration target until licensing, reproducibility and runtime checks pass.
