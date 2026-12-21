# Pour Target Geometry 0.1.0

## Purpose

Computes bottle and TCP targets in a caller-selected frame from observed bottle pose, wrist estimate and target bowl pose.

## Entry and dependencies

Entrypoint: `skill.py:targets`.

Requirements: Python, NumPy and SciPy. The caller supplies measured geometry.

## Coverage

The version is experimental. An offline import or calculation check does not replace end-to-end validation in the original runtime.

## Limits

Returns target poses only. It does not solve IK, check clearance or command motion.
