"""Offline image-space error Skill."""

from math import hypot


def run(target_center_px, gripper_center_px, image_size=(640, 480)):
    target_x, target_y = map(float, target_center_px)
    gripper_x, gripper_y = map(float, gripper_center_px)
    width, height = map(float, image_size)
    if width <= 0 or height <= 0:
        raise ValueError("image_size must be positive")
    error_u = target_x - gripper_x
    error_v = target_y - gripper_y
    return {
        "target_center_px": [target_x, target_y],
        "gripper_center_px": [gripper_x, gripper_y],
        "error_u_px": error_u,
        "error_v_px": error_v,
        "error_norm_px": hypot(error_u, error_v),
        "error_u_normalized": error_u / width,
        "error_v_normalized": error_v / height,
    }
