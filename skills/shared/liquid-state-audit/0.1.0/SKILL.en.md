# Liquid State Readback Audit 0.1.0

## Purpose

Compares recorded and read-back rigid-body, joint and liquid-particle fields and reports maximum absolute differences.

## Entry and dependencies

Entrypoint: `skill.py:compare_readback`.

Requirements: Python and NumPy. Inputs are recorded and read-back arrays.

## Coverage

The version is experimental. An offline import or calculation check does not replace end-to-end validation in the original runtime.

## Limits

Compares recorded fields only. It does not prove complete solver state or next-state equivalence.
