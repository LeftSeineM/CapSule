"""Retreat one arm along its planned waypoints back to the plan start pose (reusable; dry run by default).

  retreat65.py <snapshot_dir> left|right [--plan mid_plan.json] [--max-step 0.5] [--live]

Reads the current joints, picks the planned waypoint among qs[0:3] (hover, approach1, grasp) that the arm is
nearest to, walks the waypoints back to hover in reverse order, then parks at the plan start pose q0.
The deviation to the picked waypoint is printed, not used as a gate. Gripper is not touched; it is printed.
Only whitelisted device stops end the run (same classification as column65.py). Without --live nothing moves.
Subdivided steps from --max-step are not collision-screened (same caveat as column65.py).
"""
import argparse
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from column65 import Runner, pose  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('snap')
    ap.add_argument('side', choices=['left', 'right'])
    ap.add_argument('--plan', default='base_plan.json')
    ap.add_argument('--max-step', type=float, default=None)
    ap.add_argument('--live', action='store_true', help='move the robot (default: dry run)')
    ap.add_argument('--at', type=int, choices=[0, 1, 2], default=None,
                    help='dry run only: pretend the arm is at qs[AT] (default 2)')
    a = ap.parse_args()
    r = Runner(a.snap, a.side, not a.live, a.plan, a.max_step)
    if not a.live:
        r.sim = r.q0.copy()
        r.sim[r.i] = r.qs[2 if a.at is None else a.at]
    s = r.state()
    q = pose(s['q'])[r.i]
    dev = [float(np.max(np.abs(q - r.qs[k]))) for k in range(3)]
    k = int(np.argmin(dev))
    r.note('retreat_start', state=s, dev=dev, nearest=k)
    print(f'retreat: side={a.side} nearest waypoint=qs[{k}] dev={dev[k]:.4f} rad (all {[round(d, 4) for d in dev]}) '
          f'grip={s["grips"][r.i]:.3f}', flush=True)
    ok, kind = r.seg('back', r.qs[k::-1])
    if ok:
        ok, kind = r.seg('park', r.q0[r.i:r.i + 1])
    r.finish('retreated' if ok else f'retreat_incomplete:{kind}')


if __name__ == '__main__':
    main()
