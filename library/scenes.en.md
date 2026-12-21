# Scene Index

A Scene is the reusable operating context for a Skill. The robot and gripper profile is shared when the physical configuration is the same. Separate profiles are recorded when hardware, calibration, or behavior differs.

| Scene ID | Environment | Purpose | Status |
| --- | --- | --- | --- |
| ex001-tower-65-sim | sim | EX001 arms, G gripper, workbench, blocks, cameras, kinematics and Real2Sim data | Public technical snapshot 1.0.0; runtime revalidation pending |
| desktop-pouring-sim | sim | EX001 arms, bottle, bowl, table, particles and cameras | Example direction; migration pending |
| desktop-pouring-real | real | Workbench, bottle, bowl, observation and calibration | Example direction; migration pending |
| pen-holder-real | real | Pen, holder, observation and local alignment | Example direction; migration pending |

The 65 models, scene data and executable sources are stored separately. See the [EX001 Scene](../scenes/sim/ex001-tower-65/1.0.0/SCENE.en.md) and [asset inventory](../docs/assets/ex001-65-simulation.en.md).
