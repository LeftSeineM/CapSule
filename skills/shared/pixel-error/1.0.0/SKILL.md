# pixel-error 1.0.0

## Purpose

Compute target-to-gripper error in image coordinates for an offline visual-servo assessment.

## Entry

Use skill.py:run.

## Inputs and preconditions

Provide target_center_px and gripper_center_px in the same image coordinate system. image_size is width and height.

## Outputs and postconditions

Returns horizontal, vertical, Euclidean, and normalized image errors. It does not emit a robot command and does not establish a camera-to-robot transform.

## Coverage

The numeric calculation is verified offline. Calibration, depth conversion, and real robot motion remain untested.

## Example

Run example.py with Python 3.
