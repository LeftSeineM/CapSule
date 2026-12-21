# EX001 85 Desktop Scan Toolkit 0.2.0

## Purpose

EX001 85 desktop scanning and manipulation sources covering geometry, wrist fitting, approach, clearance, grip/open loops and observations. Network and credential helpers are filtered out.

## Entry

`skill.py:run_approach`

## Requirements

EX001 85 SDK/runtime, calibration, camera models, collision libraries and original scene inputs.

## Status and limits

Experimental source snapshot. Some helpers are excluded; the remaining snapshot is not independently runnable and never commands a device here.


The skill.py:call entrypoint fails closed until a local platform adapter and vendor runtime are installed. A repository checkout alone cannot open the on-site device.

Device identity is represented by a local configuration marker. Configure it for the approved platform before execution.
