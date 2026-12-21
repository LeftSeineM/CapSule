"""Offline, read-only: plan the two spare posts (mid columns) onto the raised long board.

  plan_mid65.py <snapshot_dir> [--frac 0.2] [--h 0.0275]

Needs <snapshot_dir>/board_measure.json (measure_board65.py). Sources = the two upright posts that
inventory() sees (left arm: y>0, right arm: y<0). Goals sit on the board axis at +-frac*L from the
board center (frac 0.2 = centres of the 2nd and 4th fifths); the left arm takes the larger-y goal.
Differs from plan_bases65.py: pick z = table, place z = board top; the long board is an obstacle;
the moved post is checked at its goal ON the board (the shared assess() would put it on the table).
Writes <snapshot_dir>/mid_plan.json in the same layout column65.py reads from base_plan.json
(plans.left_base / right_base -> chosen.q, chosen.tilt, q0).
No robot connection, no motion. Default python (needs cv2). Not validated on the robot.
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
from paths import plan_arm, screen  # noqa: E402
from newscene import inventory, decode_depth, arm_models  # noqa: E402
from robot import DIMS  # noqa: E402

TILTS = [45, 40, 35, 50, 30]
PHASE_IX = [('open', [0, 0], None), ('hover', [0, 1], [.79] * 2), ('approach', [1, 2, 3], [.79] * 3),
            ('close', [3, 3], [.79, .24]), ('lift', [3, 4, 5], [.28] * 3), ('carry', list(range(5, 14)), [.28] * 9),
            ('seat', [13, 14, 15], [.28] * 3), ('release', [15, 15], [.28, .79]), ('withdraw', [15, 16, 17], [.71] * 3)]


def path_for(i, obj, goal, tilt, h, pick_z, place_z):
    axis = np.array(obj['axis']) * np.sign(obj['axis'][0])
    yaw = -np.arctan2(*axis[::-1])
    return plan_arm(i, np.r_[obj['center'], pick_z + h], np.r_[goal, place_z + h + .0018], axis, tilt, 1, 0., False, yaw)


def assess(scene, name, i, q0, grips, qs, goal, arms, floor, place_z):
    """Copy of paths.assess, except the moved post stands at place_z (board top) at its goal."""
    obj = scene[name]
    a = np.stack([np.vstack([q0[i], qs]), np.tile(q0[1 - i], (len(qs) + 1, 1))], axis=1)
    q = a if i == 0 else a[:, ::-1]
    goalobj = dict(obj, center=list(goal), axis=[1., 0.], support_z=place_z)
    boxes = dict(scene)
    boxes['right_edge'] = dict(center=[.664, -.485], axis=[1., 0.], dims=[.19, .105, .1], support_z=floor)
    blocked, cl = {}, {}
    for k, ix, ws in PHASE_IX:
        if ws is None:
            ws = [grips[i], .79]
        width = np.tile(grips, (len(ix), 1))
        width[:, i] = ws
        target = k in ('release', 'withdraw')
        env = dict(boxes, **{name: goalobj}) if target else boxes
        r = screen(arms, q[ix], width, dict(floor=floor, objects=env),
                   {name} if k in ('close', 'lift', 'carry', 'seat', 'release') else set())
        if r['conflicts']:
            blocked[k] = r['conflicts']
        cl[k] = r
    return cl, blocked


def main(snap, frac, h):
    snap = Path(snap)
    bm = json.loads((snap / 'board_measure.json').read_text(encoding='utf-8'))
    floor_t, objs = inventory((snap / 'head.jpg').read_bytes(), decode_depth((snap / 'depth.bin').read_bytes()))
    floor_t = float(floor_t)
    state = json.loads((snap / 'observe.json').read_text(encoding='utf-8'))['state']
    q0 = np.asarray(state['q'], float).reshape(2, 6)
    grips = list(state['grips'])
    posts = [o for o in objs if o['kind'] == 'post']
    left = [p for p in posts if p['center'][1] > 0]
    right = [p for p in posts if p['center'][1] < 0]
    if len(left) != 1 or len(right) != 1:
        raise SystemExit(f'need exactly one upright post per side, found left={len(left)} right={len(right)}')
    from roofseg65 import roof_from_snapshot  # noqa: E402
    cap = roof_from_snapshot((snap / 'head.jpg').read_bytes(), (snap / 'depth.bin').read_bytes(), floor_t)
    if cap is None:
        raise SystemExit('green cap not found - refusing to plan with a guessed envelope')
    c, a = np.asarray(bm['center']), np.asarray(bm['axis'])
    if a[1] < 0:
        a = -a
    top = float(bm['board_top_z'])
    L = DIMS['long'][0]
    goals = [(c + frac * L * a).tolist(), (c - frac * L * a).tolist()]   # left arm: larger y
    board = dict(kind='long', center=c.tolist(), axis=a.tolist(), dims=DIMS['long'],
                 support_z=top - DIMS['long'][2], method='measure_board65')
    scene = {o['kind']: o for o in objs if o['kind'] != 'post'}
    scene.update(cap=cap, long=board, left_base=left[0], right_base=right[0])
    arms = arm_models()
    print(f'table z {floor_t:.4f}  board top z {top:.4f} ({(top - floor_t) * 1000:.1f} mm above table)')
    print('goals (L,R):', np.round(goals, 4).tolist(), f'frac={frac}')
    report = {}
    for i, name in enumerate(['left_base', 'right_base']):
        obj = scene[name]
        print(f'\n== {name} src={np.round(obj["center"], 3).tolist()} goal={np.round(goals[i], 4).tolist()}')
        opts = []
        for tilt in TILTS:
            try:
                q = path_for(i, obj, goals[i], tilt, h, floor_t, top)
            except ValueError as e:
                print(f'  tilt {tilt}: IK fail {e}')
                continue
            cl, bad = assess(scene, name, i, q0, grips, q, goals[i], arms, floor_t, top)
            fl = min(s['min_floor_mm'] for s in cl.values())
            jump = float(np.max(abs(np.diff(np.vstack([q0[i], q]), axis=0))))
            print(f'  tilt {tilt}: conflicts={list(bad) or "none"} min_floor={fl:.1f}mm max_joint_step={jump:.3f}rad waypoints={len(q)}')
            opts.append(dict(tilt=tilt, blocked=bad, min_floor_mm=fl, max_step=jump, q=np.asarray(q).tolist()))
        ok = [o for o in opts if not o['blocked']]
        report[name] = dict(source=obj, goal=goals[i], chosen=ok[0] if ok else None, options=opts)
        print('  chosen tilt:', ok[0]['tilt'] if ok else 'NONE')
    out = snap / 'mid_plan.json'
    out.write_text(json.dumps(dict(scene=scene, q0=q0.tolist(), grips=grips, plans=report), ensure_ascii=False,
                              indent=1, default=lambda x: np.asarray(x).tolist()), encoding='utf-8')
    print('\nwritten', out)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('snap')
    ap.add_argument('--frac', type=float, default=.2)
    ap.add_argument('--h', type=float, default=.0275)
    a = ap.parse_args()
    main(a.snap, a.frac, a.h)
