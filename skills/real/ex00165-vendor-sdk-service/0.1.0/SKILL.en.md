# EX001 65 厂商 SDK 会话与观测 0.1.0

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


Device identities are represented by a local configuration marker and must be configured for the approved target.
