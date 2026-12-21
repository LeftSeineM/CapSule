# EX001 85 Particle Pour Evidence Audit 0.1.0

## Purpose

Classifies recorded particles into bottle, bowl and elsewhere, checks direction estimates and computes stable retention.

## Entry and dependencies

Entrypoint: `skill.py:classify_particles`.

Requirements: Python and NumPy. Full audit also requires matching archived frames and trajectories.

## Coverage

The version is experimental. An offline import or calculation check does not replace end-to-end validation in the original runtime.

## Limits

Audits supplied records only. It does not produce motion or equal physical particle counting.
