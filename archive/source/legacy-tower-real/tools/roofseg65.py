"""Offline, read-only: measure the green roof/cap piece from a head snapshot (colour mask + aligned depth).

roof_from_snapshot(head_bytes, depth_raw, margin=0.01) -> dict usable as a planner obstacle, or None.
Added 2026-12-17 because inventory() does not see this piece; the earlier pixel-estimated envelope was ~9 cm off.
"""
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.ndimage import label

ISAAC = Path(r'CONFIGURE_LOCAL_PATH') / '成果展示' / 'Isaac_EX001搭塔'
if str(ISAAC) not in sys.path:
    sys.path.insert(0, str(ISAAC))
from robot import CAL  # noqa: E402
from sdk_observation import align  # noqa: E402
from tower_support import decode_depth  # noqa: E402
import real_scene  # noqa: E402


def roof_from_snapshot(head_bytes, depth_raw, floor, margin=0.01, min_px=150):
    rgb = cv2.imdecode(np.frombuffer(head_bytes, np.uint8), cv2.IMREAD_COLOR)
    dep = decode_depth(depth_raw)
    intr = dict(di=[CAL['depth_K'], []], ci=[CAL['head_K'], CAL['head_D']])
    color, plane = align(rgb[:, :, ::-1].copy(), dep, dict(depth=CAL['depth'], intr=intr))
    xyz = real_scene.cloud(plane)
    r, g, b = color.astype(float).transpose(2, 0, 1)
    lab, n = label((g > 1.05 * r) & (g > 1.1 * b) & (g > 40))
    best = None
    for i in range(1, n + 1):
        mk = lab == i
        if mk.sum() < min_px:
            continue
        p = xyz[mk & (plane > 0)]
        h = p[:, 2] - floor
        p = p[(h > -0.01) & (h < 0.06)]
        if len(p) < 100:
            continue
        xy = p[:, :2]
        if not (0.34 < np.median(xy[:, 0]) < 1.04 and abs(np.median(xy[:, 1])) < 0.55):
            continue  # outside table work area (e.g. green on the robot)
        if best is None or len(p) > len(best):
            best = p
    if best is None:
        return None
    (cx, cy), (w, h), ang = cv2.minAreaRect((best[:, :2] * 1000).astype(np.float32))
    a = np.deg2rad(ang)
    top = float(np.quantile(best[:, 2] - floor, 0.9))
    return dict(kind='cap', center=[cx / 1000, cy / 1000], axis=[float(np.cos(a)), float(np.sin(a))],
                dims=[w / 1000 + 2 * margin, h / 1000 + 2 * margin, max(top, 0.02) + 0.01],
                support_z=float(floor), method='green_mask_depth', measured_mm=[round(w, 1), round(h, 1)])
