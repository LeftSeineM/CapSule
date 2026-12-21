# EX001 Dual-Arm 65 Simulation Asset Inventory

中文版本：[ex001-65-simulation.md](ex001-65-simulation.md)。

## Current status

The 65 simulation material is organized by type in the public repository. Models, USD/URDF configuration, scene data, calibration, tracks and replay observations are stored in [Scene 1.0.0](../../scenes/sim/ex001-tower-65/1.0.0/SCENE.en.md). Executable sources enter versioned `skills/` routes. The Scene is a public technical snapshot; runtime revalidation is tracked separately.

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

## Public organization

The gripper model bundle preserves its original bytes and SHA-256 under Scene `models/`. The replay archive has been split: scene XML, tracks, model configuration, calibration, replay data and recordings live under `scenes/sim/ex001-tower-65/1.0.0/replay/`. Executable scripts are not stored in Scene.

The first experimental Skill batch contains simulation kinematics, particle pouring and legacy RoboDojo sources, real-world alignment and visual-servo assessment, plus shared geometry, pacing and state-audit calculations. Each version records provenance, entrypoint and runtime limits. Mixed archives are not placed in `skills/` or `scenes/`; remaining historical sources stay in the migration inventory.
