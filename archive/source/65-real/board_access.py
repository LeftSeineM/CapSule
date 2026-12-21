"""Offline check for a future vertical lift intersecting a planned slab."""
import json
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent


def outline(part):
    axis = np.asarray(part["axis"][:2], float)
    axis /= np.linalg.norm(axis)
    basis = np.array([axis, [-axis[1], axis[0]]])
    signs = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
    half = np.asarray(part["dims"][:2]) / 2
    return ((part["center"][:2] + (signs * half) @ basis) * 1000).astype(np.float32)


def lift_clearance(moving, overhead):
    area, _ = cv2.intersectConvexConvex(outline(moving), outline(overhead))
    if area <= 0:
        return {"投影重叠平方毫米": 0, "初筛": "无直接遮挡"}
    gap = overhead["support_z"] - moving["support_z"] - moving["dims"][2]
    return {"投影重叠平方毫米": round(area), "可竖直上移毫米": round(1000 * gap, 1),
            "初筛": "优先暂移或更改落点"}


if __name__ == "__main__":
    folder = ROOT.parents[1] / ".tmp/sdk-tower/sol65-full-1214-planning"
    before = json.loads((folder / "restart_board_scene.json").read_bytes())["objects"]
    after = json.loads((folder / "upperright_scene.json").read_bytes())["objects"]
    shift = json.loads((folder / "restart_board_shift.json").read_bytes())
    center = np.add(before["base_board"]["center"][:2], shift)
    planned = dict(before["base_board"], center=center.tolist(), support_z=before["left_base"]["center"][2])
    output = {
        "架板前按计划投影": lift_clearance(before["upper_board"], planned),
        "挪开后按实测投影": lift_clearance(after["upper_board"], after["base_board"]),
    }
    print(output)
    (ROOT / "65_架板前取件复核.json").write_text(
        json.dumps(output, ensure_ascii=False, indent=2), encoding="utf-8")
