"""CAP entry planner for the 85 desktop bottle-to-black-bowl scene.

This is a planning entry. The official RoboDojo task remains responsible for
reset, native action accounting, particle simulation, and terminal success.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from desktop85_scene_adapter import load_scene, object_contract, select_waist_profile, validate_runtime_layout
from slow_pour_schedule import paced_stages


def plan(env, source_joints_rad, lift_m: float, tilt_deg: float, stages: list[dict]) -> dict:
    scene = load_scene()
    contract = object_contract(scene)
    profile = select_waist_profile(lift_m)
    validate_runtime_layout(env, lift_m)
    source = np.asarray(source_joints_rad, dtype=float)
    if source.shape != (6,) or not np.isfinite(source).all():
        raise ValueError("source joints must be a finite six-joint vector")
    if not stages or len(stages) != 3:
        raise ValueError("expected approach, controlled pour, and retreat stages")
    paced = paced_stages(source.tolist(), stages)
    return {
        "scene_id": scene["scene_id"],
        "robot": "EX001-85",
        "arm": "left",
        "lift_m": float(lift_m),
        "tilt_deg": float(tilt_deg),
        "bottle_center_m": contract["bottle_center_m"],
        "bowl_center_m": contract["bowl_center_m"],
        "waist_profile": profile,
        "source_joints_rad": source.tolist(),
        "slow_pour": True,
        "stages": paced,
        "official_success_left_unchanged": True,
    }


def write_plan(path: str | Path, plan_data: dict) -> None:
    Path(path).write_text(json.dumps(plan_data, ensure_ascii=False, indent=2), encoding="utf-8")
