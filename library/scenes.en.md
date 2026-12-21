# Scene Index

A Scene is the reusable operating context for a Skill. The robot and gripper profile is shared when the physical configuration is the same. Separate profiles are recorded when hardware, calibration, or behavior differs.

| Scene ID | Environment | Purpose | Status |
| --- | --- | --- | --- |
| ex001-tower-65-sim | sim | EX001 arms, G gripper, workbench, blocks, cameras, kinematics and Real2Sim material | Located internally; publication audit pending |
| desktop-pouring-sim | sim | EX001 arms, bottle, bowl, table, particles and cameras | Example direction; migration pending |
| desktop-pouring-real | real | Workbench, bottle, bowl, observation and calibration | Example direction; migration pending |
| pen-holder-real | real | Pen, holder, observation and local alignment | Example direction; migration pending |

The 65 material is recorded in the [EX001 simulation asset inventory](../docs/assets/ex001-65-simulation.en.md). It does not claim a runnable public Scene version.
