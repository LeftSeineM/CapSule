# EX001 65 Tower Kinematics and Planning 0.1.0

## Purpose

Provides forward kinematics, inverse solving, grasp frames and arm path planning from the stored calibration.

## Entry and dependencies

Entrypoint: `skill.py:plan`.

Requirements: Python, NumPy and SciPy. calibration.json is included beside the implementation.

## Coverage

The version is experimental. An offline import or calculation check does not replace end-to-end validation in the original runtime.

## Limits

Produces kinematics and path results only. Outer runtime must check collision, synchronization and device constraints.
