"""Offline, read-only: measure where the fingers actually closed on each base post (feedback: grasp a bit
toward the back, descent a bit deep). Uses planned close waypoint (qs[2]) and the real readback after close
(first point of the logged 'lift' request path). No robot connection, no motion.
"""
import json
import os
import sys
from pathlib import Path

import numpy as np

W = Path(r'CONFIGURE_LOCAL_PATH')
M = W / '.tmp' / 'prove65-new0821'
I = W / '成果展示' / 'Isaac_EX001搭塔'
sys.path[:0] = [str(M), str(M.parent / 'cap_cv'), str(I), str(W / '.tmp'), str(W / '.tmp' / 'sdk-tower')]
os.chdir(W)
from robot import fk  # noqa: E402
from tower_clearance import arm_models, geometry  # noqa: E402

RUNS = W / '.tmp' / 'tower_v2' / 'runs'
SCENE = W / '.tmp' / 'tower_v2' / 'scene'
PLAN = {'left': SCENE / '1216-225213' / 'base_plan.json', 'right': SCENE / '1216-230330' / 'base_plan.json'}
POST_H = 0.038


def run_rows(side):
    for d in sorted((p for p in RUNS.glob(f'*_{side}_base') if p.is_dir()), reverse=True):
        f = d / 'steps.jsonl'
        if not f.exists():
            continue
        rows = [json.loads(l) for l in f.read_text(encoding='utf-8').splitlines() if l.strip()]
        if any(r.get('kind') == 'request' and r.get('phase') == 'lift' for r in rows):
            return d, rows
    return None, []


def fingers(arm, q, w):
    _, links = arm.fk(q, w)
    return [np.asarray(geometry.pt(links[k], v), float) for k, v in arm.mesh.items()
            if k.endswith(('gripper_left_link', 'gripper_right_link'))]


def frame(obj):
    a = np.asarray(obj['axis'], float)[:2]
    a = a / np.linalg.norm(a) * np.sign(a[0] or 1)
    return np.asarray(obj['center'], float), a, np.array([-a[1], a[0]])


def review(side, arms):
    i = int(side == 'right')
    plan = json.loads(PLAN[side].read_text(encoding='utf-8'))
    entry = plan['plans'][side + '_base']
    obj = entry['source']
    floor = float(obj['support_z'])
    qs = np.asarray(entry['chosen']['q'], float)
    c, a, n = frame(obj)
    d, rows = run_rows(side)
    lift = next(r for r in rows if r.get('kind') == 'request' and r.get('phase') == 'lift')
    q_act = np.asarray(lift['command']['path'][0], float).reshape(2, 6)[i]
    close = next((r for r in rows if r.get('kind') == 'receipt' and r.get('phase') == 'close'), {})
    grips = (close.get('reply') or {}).get('actual_grips') or [0.29, 0.29]
    w = float(grips[i])
    appr = next((r for r in rows if r.get('kind') == 'receipt' and r.get('phase') == 'approach'), {})
    print(f'\n===== {side}_base  run={d.name if d else None}  post center={np.round(c,4).tolist()} '
          f'axis={np.round(a,3).tolist()} floor={floor:.4f}  grip_after_close={w:.3f}')
    print('  approach receipt keys:', sorted((appr.get('reply') or {}).keys()))
    out = {}
    for label, q in (('plan', qs[2]), ('actual', q_act)):
        p, R = fk(i, q)
        p = np.asarray(p, float)
        dd = p[:2] - c
        cl = np.vstack(fingers(arms[i], q, w))
        tip = float(cl[:, 2].min() - floor)
        band = cl[(cl[:, 2] > floor + 0.002) & (cl[:, 2] < floor + POST_H)]
        rec = dict(tcp_along_mm=float(dd @ a * 1000), tcp_across_mm=float(dd @ n * 1000),
                   tcp_dx_robot_mm=float(dd[0] * 1000), tcp_dy_mm=float(dd[1] * 1000),
                   tcp_h_mm=float((p[2] - floor) * 1000), finger_tip_above_table_mm=tip * 1000,
                   finger_below_post_top_mm=(POST_H - tip) * 1000, band_pts=int(len(band)))
        if len(band):
            bc = band[:, :2].mean(0) - c
            rec.update(contact_along_mm=float(bc @ a * 1000), contact_across_mm=float(bc @ n * 1000),
                       contact_dx_robot_mm=float(bc[0] * 1000), contact_dy_mm=float(bc[1] * 1000))
        out[label] = rec
        print(f'  [{label:6}] ' + '  '.join(f'{k}={v:.1f}' if isinstance(v, float) else f'{k}={v}' for k, v in rec.items()))
    print('  actual-plan joint max |dq| = %.4f rad' % float(np.max(abs(q_act - qs[2]))))
    return out


if __name__ == '__main__':
    arms = arm_models()
    res = {s: review(s, arms) for s in ('left', 'right')}
    (RUNS / 'grasp_review.json').write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding='utf-8')
    print('\nwritten', RUNS / 'grasp_review.json')
    print('note: +dx_robot = farther from robot ("back" in the head view); post height 38 mm')
