# Slow Pour Command Pacing 0.1.0

## Purpose

Subdivides coarse joint targets for controlled pouring while preserving the final withdrawal stage.

## Entry and dependencies

Entrypoint: `skill.py:paced_commands`.

Requirements: Python standard library only.

## Coverage

The version is experimental. An offline import or calculation check does not replace end-to-end validation in the original runtime.

## Limits

Generates joint targets only. The caller must check equipment and safety conditions before execution.
