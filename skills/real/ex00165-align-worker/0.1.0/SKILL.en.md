# EX001 65 Local Alignment Worker 0.1.0

## Purpose

Provides two-dimensional axis normalization, residual computation and a local alignment worker for measured planes.

## Entry and dependencies

Entrypoint: `skill.py:Align`.

Requirements: Python and NumPy. The caller supplies observations, reference frames and execution context.

## Coverage

The version is experimental. An offline import or calculation check does not replace end-to-end validation in the original runtime.

## Limits

Depends on the original task conventions. It does not connect to or command the physical robot.
