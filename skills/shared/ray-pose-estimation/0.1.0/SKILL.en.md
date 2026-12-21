# Ray and Plane Pose Estimation 0.1.0

## Purpose

Estimates local geometric poses from pixel rays, triangulation and plane fitting.

## Entry and dependencies

Entrypoint: `skill.py:solve_local_pose`.

Requirements: Python, NumPy, SciPy and OpenCV. The caller supplies camera geometry and pixel observations.

## Coverage

The version is experimental. An offline import or calculation check does not replace end-to-end validation in the original runtime.

## Limits

Geometry and calibration must be valid. This package does not acquire images or control a device.
