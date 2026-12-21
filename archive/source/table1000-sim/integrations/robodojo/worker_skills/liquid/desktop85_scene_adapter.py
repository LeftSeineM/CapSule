"""Scene contract for the real 85 EX001 desktop layout.

The adapter keeps scene construction separate from the official task evaluator.
It only checks labels, geometry, and the selected 85 waist-height profile.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np


SCENE_FILE = Path(__file__).resolve().parents[5] / "asset_sources" / "scenes" / "ex001_85_desktop_bottle_bowl" / "scene.json"
VALID_LIFT_M = (0.50, 0.42)


def load_scene(path: Path = SCENE_FILE) -> dict:
    scene = json.loads(path.read_text(encoding="utf-8"))
    if scene.get("source_serial") != "CONFIGURE_DEVICE_SERIAL":
        raise ValueError("scene is not bound to EX001-85")
    return scene


def object_contract(scene: dict) -> dict:
    bottle = np.asarray(scene["objects"]["bottle"]["center_m"], dtype=float)
    bowl = np.asarray(scene["objects"]["black_bowl"]["center_m"], dtype=float)
    if bottle.shape != (3,) or bowl.shape != (3,):
        raise ValueError("object centers must be 3D")
    if not bottle[0] < bowl[0]:
        raise ValueError("bottle must be left of black bowl in the scene contract")
    return {
        "bottle_center_m": bottle.tolist(),
        "bowl_center_m": bowl.tolist(),
        "bottle_radius_m": float(scene["objects"]["bottle"]["radius_m"]),
        "bowl_radius_m": float(scene["objects"]["black_bowl"]["outer_radius_m"]),
    }


def select_waist_profile(lift_m: float) -> dict:
    lift_m = float(lift_m)
    if not any(abs(lift_m - candidate) < 1e-6 for candidate in VALID_LIFT_M):
        raise ValueError(f"unsupported EX001-85 lift profile: {lift_m}")
    return {
        "lift_m": lift_m,
        "robot": "EX001-85",
        "left_arm_active": True,
        "right_arm_active": False,
        "source": "measured 85 live readback",
    }


def validate_runtime_layout(env, lift_m: float) -> dict:
    scene = load_scene()
    contract = object_contract(scene)
    profile = select_waist_profile(lift_m)
    layout = env.scene_manager.layout_manager
    for label in ("bottle", "cup", "wine"):
        layout.get_instance_name(env_idx=0, label=label)
    return {"scene": scene["scene_id"], "contract": contract, "profile": profile}
