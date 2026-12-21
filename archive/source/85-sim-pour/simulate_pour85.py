"""Offline 85 EX001 bottle-to-bowl planning check.

This file uses the measured 85 kinematic model and the reusable Liquid skill
schedule. It produces a geometry and trajectory preflight. It does not claim
an Isaac/RoboDojo physics rollout.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[2]
MODEL_DIR = ROOT / "成果展示" / "桌面主动扫描-85号"
OUT_DIR = Path(__file__).resolve().parent
SCENE_FILE = OUT_DIR / "desktop_scene_layout.json"
sys.path.insert(0, str(MODEL_DIR))

import envelope85_adapter  # noqa: E402


JOINT_NAMES = [f"left_arm_joint{i}" for i in range(1, 7)]
INITIAL_Q = np.array(
    [0.12827682, 0.00402641, -0.03317261, 0.05359745, -0.02155304, 0.04406071]
)


def fk_tip(q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    envelope85_adapter.envelope.q.update(dict(zip(JOINT_NAMES, q)))
    transform = envelope85_adapter.envelope.fk("left_arm_gripper_base_link")
    tip = transform[:3, 3] + transform[:3, :3] @ np.array([0.217, 0.0, -0.01])
    return tip, transform[:3, :3]


def solve_pose(position: np.ndarray, orientation: np.ndarray, seed: np.ndarray) -> tuple[np.ndarray, float]:
    lower, upper = envelope85_adapter.joint_limits()

    def residual(q: np.ndarray) -> np.ndarray:
        actual_position, actual_orientation = fk_tip(q)
        rotation_error = Rotation.from_matrix(actual_orientation @ orientation.T).as_rotvec()
        return np.r_[(actual_position - position) * 10.0, rotation_error * 0.35]

    result = least_squares(
        residual,
        np.clip(seed, lower + 1e-3, upper - 1e-3),
        bounds=(lower + 1e-3, upper - 1e-3),
        max_nfev=3000,
    )
    return result.x, float(np.linalg.norm(result.fun))


def smooth_path(start: np.ndarray, end: np.ndarray, points: int = 41) -> np.ndarray:
    rows = []
    for fraction in np.linspace(0.0, 1.0, points):
        weight = fraction * fraction * (3.0 - 2.0 * fraction)
        rows.append(start + weight * (end - start))
    return np.asarray(rows)


def path_metrics(path: np.ndarray) -> dict:
    steps = np.abs(np.diff(path, axis=0))
    return {
        "points": int(len(path)),
        "max_joint_step_rad": float(steps.max(initial=0.0)),
        "max_joint_speed_proxy_rad_per_point": float(steps.max(initial=0.0)),
        "finite": bool(np.isfinite(path).all()),
        "within_limits": bool(envelope85_adapter.within_limits(path)),
    }


def plan_round(name: str, lift_m: float, tilt_deg: float) -> dict:
    scene = json.loads(SCENE_FILE.read_text(encoding="utf-8"))
    bottle_center = np.asarray(scene["objects"]["bottle"]["scene_local_center_m"], dtype=float)
    bowl_center = np.asarray(scene["objects"]["black_bowl"]["scene_local_center_m"], dtype=float)
    table_z = float(scene["table"]["plane_coefficients"][2])
    bottle_center[2] += table_z
    bowl_rim = bowl_center.copy()
    bowl_rim[2] += table_z + float(scene["objects"]["black_bowl"]["rim_height_m"])
    base_orientation = envelope85_adapter.home_orientation()
    pour_orientation = Rotation.from_euler("z", tilt_deg, degrees=True).as_matrix() @ base_orientation

    seed = INITIAL_Q.copy()
    stages = []
    stage_targets = {
        "approach": bottle_center + np.array([0.0, 0.0, 0.16]),
        "pregrasp": bottle_center + np.array([0.0, 0.0, 0.08]),
        "grasp": bottle_center,
        "lift": bottle_center + np.array([0.0, 0.0, 0.14]),
        "pour": bowl_rim + np.array([-0.02, 0.0, 0.10]),
    }

    for stage, target_position in stage_targets.items():
        orientation = pour_orientation if stage == "pour" else base_orientation
        q, residual = solve_pose(target_position, orientation, seed)
        path = smooth_path(seed, q, points=61 if stage in ("approach", "pour") else 41)
        stages.append(
            {
                "stage": stage,
                "target_position_m": target_position.tolist(),
                "target_joints_rad": q.tolist(),
                "ik_residual": residual,
                "path_metrics": path_metrics(path),
                "path": path.tolist(),
            }
        )
        seed = q

    return {
        "round": name,
        "lift_m": lift_m,
        "tilt_deg": tilt_deg,
        "source": "desktop_scene_layout.json + 85号 live85.urdf + calibration.json",
        "scene_status": scene["layout_validation"]["status"],
        "scene_file": str(SCENE_FILE.name),
        "bottle_center_m": bottle_center.tolist(),
        "bowl_rim_m": bowl_rim.tolist(),
        "stages": stages,
        "success_criteria": [
            "夹爪两侧包住瓶身主体并通过试抬",
            "瓶口进入黑碗口上方安全区域",
            "倾斜期间瓶身姿态保持且粒子进入碗内",
            "撤离后瓶子与黑碗状态满足官方任务判据",
        ],
    }


def main() -> None:
    rounds = [
        plan_round("round1_baseline_lift_050_flat", lift_m=0.50, tilt_deg=0.0),
        plan_round("round2_adapted_lift_042_tilt_045", lift_m=0.42, tilt_deg=45.0),
    ]
    for index, report in enumerate(rounds, start=1):
        (OUT_DIR / f"round{index}_report.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
        )
    summary = {
        "status": "offline_preflight_complete",
        "rounds": [
            {
                "name": report["round"],
                "lift_m": report["lift_m"],
                "tilt_deg": report["tilt_deg"],
                "all_paths_finite": all(s["path_metrics"]["finite"] for s in report["stages"]),
                "all_paths_within_limits": all(s["path_metrics"]["within_limits"] for s in report["stages"]),
                "max_step_rad": max(s["path_metrics"]["max_joint_step_rad"] for s in report["stages"]),
            }
            for report in rounds
        ],
        "physics_rollout": "not_run",
        "reason": "The local workspace contains the reusable skill code but not the installed RoboDojo/Isaac runtime.",
    }
    (OUT_DIR / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
