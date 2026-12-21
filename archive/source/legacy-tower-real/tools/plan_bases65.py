"""Offline, read-only: plan 45-deg oblique pick-and-place paths for both base posts from a pulled snapshot.

  plan_bases65.py <snapshot_dir>
Uses the 12-16 helpers unchanged (.tmp/prove65-new0821/paths.py: split / postpath / assess).
Source positions come from the fresh inventory (no hard-coded 12-16 source check).
No robot connection, no motion.
"""
import json
import os
import sys
from pathlib import Path

import numpy as np

W = Path(r'CONFIGURE_LOCAL_PATH')
M = W / '.tmp' / 'prove65-new0821'
ISAAC = W / '成果展示' / 'Isaac_EX001搭塔'
# 12-16 helpers resolve '.tmp' relative to the cwd (offline65_posts: Path('.tmp').absolute()),
# so run from the workspace root like the original sessions did.
sys.path[:0] = [str(M), str(M.parent / 'cap_cv'), str(ISAAC), str(W / '.tmp'), str(W / '.tmp' / 'sdk-tower')]
os.chdir(W)
from paths import split, postpath, assess  # noqa: E402
from newscene import inventory, decode_depth, arm_models  # noqa: E402

GOALS = [[0.69, 0.07], [0.69, -0.15]]  # left goal moved right 2026-12-17 (was 0.15): user asked for larger, more rightward move
TILTS = [45, 40, 35, 50, 30]
H = 0.0275  # left claw +5.5mm (user 2026-12-17)


def mm(a, b):
    return float(np.linalg.norm(np.subtract(a, b)) * 1000)


def main(snap):
    snap = Path(snap)
    floor, objs = inventory((snap / 'head.jpg').read_bytes(), decode_depth((snap / 'depth.bin').read_bytes()))
    state = json.loads((snap / 'observe.json').read_text(encoding='utf-8'))['state']
    q0 = np.asarray(state['q'], float).reshape(2, 6)
    grips = list(state['grips'])
    scene = split(objs)
    # Thin cap not detected by inventory(): conservative box from head-image estimate (left of left-front post,
    # pixel ~(260,390) vs left-front post ~(350,430) at table (0.672,0.312)). Estimate only; check on site.
    lf = np.asarray(scene['left_base']['center'])
    from roofseg65 import roof_from_snapshot  # noqa: E402
    cap = roof_from_snapshot((snap / 'head.jpg').read_bytes(), (snap / 'depth.bin').read_bytes(), float(floor))
    if cap is None:
        raise SystemExit('green cap not found in snapshot - refusing to plan with a guessed envelope')
    scene['cap'] = cap
    arms = arm_models()
    print('floor', round(float(floor), 4), 'q0 max |rad|', round(float(np.max(abs(q0))), 4), 'grips', np.round(grips, 4).tolist())
    print('cap envelope (estimate)', np.round(cap['center'], 3).tolist(), cap['dims'])
    report = {}
    for i, name in enumerate(['left_base', 'right_base']):
        obj = scene[name]
        print(f'\n== {name} src={np.round(obj["center"], 3).tolist()} axis={np.round(obj["axis"], 3).tolist()} '
              f'goal={GOALS[i]} move={mm(obj["center"], GOALS[i]):.0f}mm')
        opts = []
        for tilt in TILTS:
            try:
                q = postpath(i, obj, GOALS[i], tilt, H)
            except ValueError as e:
                print(f'  tilt {tilt}: IK fail {e}')
                continue
            cl, bad = assess(scene, i, q0, grips, q, GOALS[i], arms)
            floor_mm = min(s['min_floor_mm'] for s in cl.values())
            jump = float(np.max(abs(np.diff(np.vstack([q0[i], q]), axis=0))))
            print(f'  tilt {tilt}: conflicts={list(bad) or "none"} min_floor={floor_mm:.1f}mm max_joint_step={jump:.3f}rad waypoints={len(q)}')
            opts.append(dict(tilt=tilt, blocked=bad, min_floor_mm=floor_mm, max_step=jump, q=np.asarray(q).tolist()))
        ok = [o for o in opts if not o['blocked']]
        report[name] = dict(source=obj, goal=GOALS[i], chosen=ok[0] if ok else None, options=opts)
        print('  chosen tilt:', ok[0]['tilt'] if ok else 'NONE')
    out = snap / 'base_plan.json'
    out.write_text(json.dumps(dict(scene=scene, q0=q0.tolist(), grips=grips, plans=report), ensure_ascii=False,
                              indent=1, default=lambda x: np.asarray(x).tolist()), encoding='utf-8')
    print('\nwritten', out)


if __name__ == '__main__':
    main(sys.argv[1])
