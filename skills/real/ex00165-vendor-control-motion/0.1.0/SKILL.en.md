# EX001 65 厂商动作控制与保护 0.1.0

Chinese: [SKILL.md](SKILL.md).

## Purpose

EX001 65 reviewed session manager and motion dispatch sources covering SDK mode, joint and end pose requests, lift, head, gripper, home, stop and postconditions.

## Entry and dependencies

Entrypoint: `skill.py:Control`.

Requires original vendor SDK, guarded executor, calibration and control manifest. No standalone simulator fallback.

## Validation and safety

Experimental hardware-facing source. It contains reviewed-operation policy and preconditions and is not an unconditional command API. No live motion, mode switch or home command was sent during this audit.

## Provenance

EX001 65 vendor control and motion sources


Device identities are represented by a local configuration marker and must be configured for the approved target.
