"""zero65.py <snapshot_dir> left|right [--plan mid_plan.json] [--step 0.125] [--live]

Move ONE arm from its CURRENT pose to the all-zero joint pose (the other arm and both grippers are not touched).
Dry run by default: reads the current state (read-only /observe), builds a joint-space path, collision-screens every
subdivided point with the same paths.screen / arm_models as screen_transition65.py, prints the result.
With --live it sends the path only if the screen shows no conflicts; otherwise it stays put and prints why.
The <snapshot_dir> only supplies the static scene (<plan> file) for the screen. Not validated on the robot.
No raise / sys.exit on a screen conflict: it reports and returns.
"""
import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from column65 import Runner, pose, W  # noqa: E402

M = W / '.tmp' / 'prove65-new0821'
sys.path[:0] = [str(M), str(M.parent / 'cap_cv'), str(W / '成果展示' / 'Isaac_EX001搭塔'), str(W / '.tmp'), str(W / '.tmp' / 'sdk-tower')]
os.chdir(W)
from paths import screen  # noqa: E402
from newscene import arm_models  # noqa: E402


def main(snap, side, plan_file, step, live):
    snap = Path(snap).resolve()
    r = Runner(str(snap), side, False, plan_file, None)  # False = real read-only observe; sending is gated by --live below
    i = r.i
    st = r.state()
    cur = pose(st['q'])
    print('current', side, np.round(cur[i], 3).tolist(), 'grips', [round(g, 3) for g in st['grips']], flush=True)
    n = max(1, int(np.ceil(float(np.max(np.abs(cur[i]))) / step)))
    rows = np.array([cur[i] * (1 - k / n) for k in range(n + 1)])
    plan = json.loads((snap / plan_file).read_text(encoding='utf-8'))
    scene = plan['scene']
    floor = float(scene['short']['support_z'])
    env = dict(scene)
    env['right_edge'] = dict(center=[.664, -.485], axis=[1., 0.], dims=[.19, .105, .1], support_z=floor)
    a = np.stack([rows, np.tile(cur[1 - i], (len(rows), 1))], axis=1)
    q = a if i == 0 else a[:, ::-1]
    width = np.tile(np.asarray(st['grips'], float), (len(rows), 1))
    res = screen(arm_models(), q, width, dict(floor=floor, objects=env), set())
    conf = list(res['conflicts'])
    print(f'screen: samples={len(rows)} max_joint_move={float(np.max(np.abs(cur[i]))):.3f}rad '
          f'conflicts={conf or "none"} min_floor={res.get("min_floor_mm")}', flush=True)
    if not live:
        r.finish('zero_dry')
        return
    if conf:
        print('not moving: screen has conflicts', flush=True)
        r.finish('zero_not_sent:screen_conflicts')
        return
    ok, kind = r.seg('back', rows[1:])
    s2 = r.state()
    dev = float(np.max(np.abs(pose(s2['q'])[i])))
    print(f'zero: ok={ok} kind={kind} max|q|={dev:.4f} grips={s2["grips"]}', flush=True)
    r.finish('zeroed' if ok else f'zero_incomplete:{kind}')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('snap')
    ap.add_argument('side', choices=['left', 'right'])
    ap.add_argument('--plan', default='mid_plan.json')
    ap.add_argument('--step', type=float, default=.125, help='rad per subdivision; the service accepts only 2..20 points per segment (sdk65_lean.py), so keep max joint move / step + 1 <= 20')
    ap.add_argument('--live', action='store_true', help='move the arm (default: dry run)')
    a = ap.parse_args()
    main(a.snap, a.side, a.plan, a.step, a.live)
