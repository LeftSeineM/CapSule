# EX001 85 Offline Visual-Servo Assessment 0.1.0

## Purpose

Reads saved labels, events and calibration to compute wrist-image error and identify missing motion prerequisites.

## Entry and dependencies

Entrypoint: `skill.py:main`.

Requirements: Python standard library. CLI arguments include labels, calibration and output paths.

## Coverage

The version is experimental. An offline import or calculation check does not replace end-to-end validation in the original runtime.

## Limits

Offline assessment only. It does not send motion or convert pixels directly into motion commands.
