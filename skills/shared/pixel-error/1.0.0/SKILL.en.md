# pixel-error 1.0.0

## Purpose

Compute target-to-gripper error in image coordinates for offline visual-servo assessment.

## Entry

Use `skill.py:run`.

## Inputs and preconditions

Provide `target_center_px` and `gripper_center_px` in the same image coordinate system, plus width and height in `image_size`.

## Outputs and postconditions

Returns horizontal, vertical, Euclidean and normalized image errors. It does not issue robot commands and does not establish a camera-to-robot transform.

## Coverage

The numeric calculation is verified offline. Camera calibration, depth conversion and closed-loop motion remain untested.

## Example

Run `example.py` with Python 3.
