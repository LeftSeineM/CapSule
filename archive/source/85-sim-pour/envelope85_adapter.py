"""Small import-safe adapter around the measured 85 EX001 kinematic model."""

from pathlib import Path
import sys

import numpy as np

MODEL_DIR = Path(__file__).resolve().parents[1] / "桌面主动扫描-85号"
sys.path.insert(0, str(MODEL_DIR))
import envelope  # noqa: E402


def joint_limits() -> tuple[np.ndarray, np.ndarray]:
    values = []
    for index in range(1, 7):
        joint = envelope.joints[f"left_arm_link{index}"].find("limit")
        values.append((float(joint.get("lower")), float(joint.get("upper"))))
    bounds = np.asarray(values, dtype=float)
    return bounds[:, 0], bounds[:, 1]


def within_limits(path: np.ndarray) -> bool:
    lower, upper = joint_limits()
    return bool(np.all(path >= lower) and np.all(path <= upper))


def home_orientation() -> np.ndarray:
    home = np.array([0.12827682, 0.00402641, -0.03317261, 0.05359745, -0.02155304, 0.04406071])
    envelope.q.update({f"left_arm_joint{i}": value for i, value in enumerate(home, start=1)})
    return envelope.fk("left_arm_gripper_base_link")[:3, :3]
