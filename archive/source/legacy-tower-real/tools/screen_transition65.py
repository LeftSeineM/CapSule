"""Offline, read-only: collision-screen the q0 -> first-waypoint transition of a saved plan (the segment column65.py
subdivides with --max-step and does NOT screen).

  screen_transition65.py <snapshot_dir> [--plan mid_plan.json] [--step 0.05]
Uses the same paths.screen / arm_models / envelope as plan_mid65.py. No robot connection, no motion.
Prints per arm: conflicts (or none), min floor clearance, sample count. Exit code is always 0; read the output.
"""
import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

W = Path(r'CONFIGURE_LOCAL_PATH')
M = W / '.tmp' / 'prove65-new0821'
ISAAC = W / '成果展示' / 'Isaac_EX001搭塔'
sys.path[:0] = [str(M), str(M.parent / 'cap_cv'), str(ISAAC), str(W / '.tmp'), str(W / '.tmp' / 'sdk-tower')]
os.chdir(W)
from paths import screen  # noqa: E402
from newscene import arm_models  # noqa: E402


def main(snap, plan_file, step):
    snap = Path(snap)
    p = json.loads((snap / plan_file).read_text(encoding='utf-8'))
    scene = p['scene']
    q0 = np.asarray(p['q0'], float).reshape(2, 6)
    grips = list(p['grips'])
    floor = float(scene['short']['support_z'])
    env = dict(scene)
    env['right_edge'] = dict(center=[.664, -.485], axis=[1., 0.], dims=[.19, .105, .1], support_z=floor)
    arms = arm_models()
    print('floor', round(floor, 4), 'step', step, 'rad; objects', sorted(env))
    for i, name in enumerate(['left_base', 'right_base']):
        ch = p['plans'][name].get('chosen')
        if not ch:
            print(f'{name}: no chosen plan - not screened')
            continue
        first = np.asarray(ch['q'], float)[0]
        n = max(1, int(np.ceil(float(np.max(np.abs(first - q0[i]))) / step)))
        seg = np.array([q0[i] + (first - q0[i]) * (j / n) for j in range(n + 1)])
        a = np.stack([seg, np.tile(q0[1 - i], (len(seg), 1))], axis=1)
        q = a if i == 0 else a[:, ::-1]
        width = np.tile(grips, (len(seg), 1))
        width[:, i] = .79
        r = screen(arms, q, width, dict(floor=floor, objects=env), set())
        print(f'{name}: samples={len(seg)} max_joint_move={float(np.max(abs(first - q0[i]))):.3f}rad '
              f'conflicts={list(r["conflicts"]) or "none"} min_floor={r.get("min_floor_mm")}')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('snap')
    ap.add_argument('--plan', default='mid_plan.json')
    ap.add_argument('--step', type=float, default=.05)
    a = ap.parse_args()
    main(a.snap, a.plan, a.step)
