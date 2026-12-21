"""Offline, read-only: find the long board (raised on its two base posts) in a pulled snapshot.

  measure_board65.py <snapshot_dir> [--lo 0.015] [--hi 0.14] [--step 0.003]

inventory() only looks for the long board at table height + its thickness, so a board standing on
posts is missed. This sweeps horizontal levels upward from the table (tower_signals.depth_patches),
keeps patches whose footprint matches DIMS['long'], and prints the best level per candidate:
top height above table, center/axis (head-camera frame, m) and the two end points.
No robot connection, no motion. Needs the python that has cv2 (default `python`, not Anaconda).
Limits: a tilted board shows up over several adjacent levels (see the spread printed); no plane fit.
Post positions under the board are NOT measured here.
"""
import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

W = Path(r'CONFIGURE_LOCAL_PATH')
ISAAC = W / '成果展示' / 'Isaac_EX001搭塔'
sys.path[:0] = [str(W / '.tmp' / 'cap_cv'), str(ISAAC), str(W / '.tmp'), str(W / '.tmp' / 'sdk-tower')]
os.chdir(W)
from robot import DIMS  # noqa: E402
from tower_cycle import inventory, decode_depth  # noqa: E402
from tower_signals import depth_patches  # noqa: E402


def main(snap, lo, hi, step):
    snap = Path(snap)
    depth = decode_depth((snap / 'depth.bin').read_bytes())
    floor, _ = inventory((snap / 'head.jpg').read_bytes(), depth)
    dims = DIMS['long']
    print(f'table z={floor:.4f}  long dims (m)={dims}')
    hits = []
    for h in np.arange(lo, hi + 1e-9, step):
        for p in depth_patches(depth, (floor + h) * 1000):
            ratio = np.asarray(p['extent']) / (1000 * np.array(dims[:2]))
            if np.any(ratio < .80) or np.any(ratio > 1.23):
                continue
            hits.append(dict(level=round(float(h), 4), **p))
    if not hits:
        print('no long-board-sized top plane between', lo, 'and', hi, 'm above the table')
        return
    hits.sort(key=lambda r: -r['pixels'])
    best = hits[0]
    c, a = np.asarray(best['center']) / 1000, np.asarray(best['axis'])
    half = dims[0] / 2
    near = [r for r in hits if np.linalg.norm(np.asarray(r['center']) / 1000 - c) < .05]
    zs = [r['height'] for r in near]
    out = dict(snapshot=str(snap), table_z=float(floor),
               board_top_z=best['height'] / 1000, top_above_table_m=round(best['height'] / 1000 - floor, 4),
               center=c.tolist(), axis=a.tolist(),
               end_a=(c + a * half).tolist(), end_b=(c - a * half).tolist(),
               extent_mm=best['extent'], pixels=best['pixels'], levels_matching=len(near),
               top_z_spread_mm=round(float(max(zs) - min(zs)), 1))
    print(json.dumps(out, ensure_ascii=False, indent=1))
    (snap / 'board_measure.json').write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding='utf-8')
    print('written', snap / 'board_measure.json')
    profile(depth, floor, dims, c, a, snap)


def profile(depth, floor, dims, c, a, snap):
    """Height of the board top along its axis: 9 segments, line fit -> end heights and tilt."""
    from tower_perception import depth_geometry  # noqa: E402
    m = depth_geometry(depth)
    z = (m.origin[2] + m.rays[:, :, 2] * depth) / 1000
    ok = (depth > 0) & (z > floor + .035) & (z < floor + .075)
    xy = (m.origin[:2] + m.rays[ok, :2] * depth[ok, None]) / 1000
    zz = z[ok]
    d = xy - c
    u, v = d @ a, d @ np.array([a[1], -a[0]])
    half, w = dims[0] / 2, dims[2 - 1]
    sel = (np.abs(u) < half - .01) & (np.abs(v) < w * .35)
    u, zz = u[sel], zz[sel]
    edges = np.linspace(-half + .01, half - .01, 10)
    rows = []
    for lo_, hi_ in zip(edges[:-1], edges[1:]):
        k = (u >= lo_) & (u < hi_)
        if k.sum() >= 15:
            rows.append(((lo_ + hi_) / 2, float(np.median(zz[k])), int(k.sum())))
    if len(rows) < 5:
        print('profile: too few segments', len(rows))
        return
    r = np.asarray(rows)
    slope, b0 = np.polyfit(r[:, 0], r[:, 1], 1)
    resid = float(np.max(np.abs(r[:, 1] - (slope * r[:, 0] + b0))) * 1000)
    res = dict(segments=[dict(u_m=round(x, 3), z_m=round(y, 4), n=n) for x, y, n in rows],
               z_end_a=float(b0 + slope * half), z_end_b=float(b0 - slope * half),
               end_a_above_table_mm=round((b0 + slope * half - floor) * 1000, 1),
               end_b_above_table_mm=round((b0 - slope * half - floor) * 1000, 1),
               tilt_deg=round(float(np.degrees(np.arctan(slope))), 2), fit_resid_mm=round(resid, 1))
    print(json.dumps(res, ensure_ascii=False, indent=1))
    (snap / 'board_profile.json').write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding='utf-8')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('snap')
    ap.add_argument('--lo', type=float, default=.015)
    ap.add_argument('--hi', type=float, default=.14)
    ap.add_argument('--step', type=float, default=.003)
    a = ap.parse_args()
    main(a.snap, a.lo, a.hi, a.step)
