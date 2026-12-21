# EX001 65 厂商 SDK 会话与观测 0.2.0

Chinese: [SKILL.md](SKILL.md).

## Purpose

EX001 65 single-owner vendor SDK service for staged observation, state readback, gripper and trajectory feedback, and recording.

## Entry and dependencies

Entrypoint: `skill.py:LeanRobot`.

Requires original vendor SDK, calibration.json, paired feedback dependencies and EX001 65 runtime.

## Validation and safety

Experimental hardware-facing source. Importing may depend on vendor modules and original host paths. This audit did not connect a robot or execute motion. Existing manufacturer protections and one-owner session rules must remain in force.

## Provenance

EX001 65 vendor session and observation sources

This version reads host and serial from CAPSULE_EX001_HOST and CAPSULE_EX001_SERIAL. Missing settings fail closed.


The skill.py:call entrypoint fails closed until a local platform adapter and vendor runtime are installed. A repository checkout alone cannot open the on-site device.

Device identity is represented by a local configuration marker. Configure it for the approved platform before execution.
