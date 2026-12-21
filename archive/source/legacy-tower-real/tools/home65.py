"""home65.py <snapshot_dir> [--go]  Move both arms from the CURRENT pose to plan q0 (home), grippers untouched.

Without --go: observe + offline collision screen only (no motion).  With --go: only if the screen is clean.
Path: joint-space interpolation, each step <= 0.6 rad; sent via Runner.seg (side=both, <=1.5 rad per command).
"""
import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import types  # noqa: E402

# board65.py has its main block outside the __name__ guard; load only the definitions before it.
_src = (HERE / 'board65.py').read_text(encoding='utf-8')
_src = _src.split('\nr = Runner(a.snap', 1)[0]
B = types.ModuleType('board65_lib')
B.__file__ = str(HERE / 'board65.py')
sys.modules['board65_lib'] = B
exec(compile(_src, B.__file__, 'exec'), B.__dict__)


def screen(plan, cur, path):
    B._offline_env()
    cwd = os.getcwd()
    os.chdir(B.W)
    try:
        import paths as P
        from newscene import arm_models
        full = np.concatenate([cur[None], path])
        out = []
        for tag, long_pose in (('scene', {}), ('goal', plan['goal'])):
            scene = dict(plan['scene'])
            scene['long'] = dict(scene['long'], **long_pose)
            r = P.screen(arm_models(), full, np.full((len(full), 2), .79),
                         dict(floor=scene['long']['support_z'], objects=scene), {'long', 'short', 'cap', 'right_edge'})
            out.append((tag, r['conflicts'], r.get('min_floor_mm')))
        return out
    finally:
        os.chdir(cwd)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('snap')
    ap.add_argument('--go', action='store_true')
    a = ap.parse_args()
    plan = json.loads((Path(a.snap) / 'board_plan.json').read_text(encoding='utf-8'))
    r = B.Runner(a.snap, False)
    st = r.state()
    cur, q0 = B.pose(st['q']), r.q0
    print('grips', st['grips'], 'max dev to q0', float(np.max(np.abs(cur - q0))), flush=True)
    if min(st['grips']) < .6:
        sys.exit('grippers not open; refuse')
    path = B.park_path(cur, q0, .6)
    print('path pts', len(path), 'max step', float(np.max(np.abs(np.diff(np.concatenate([cur[None], path]), axis=0)))), flush=True)
    res = screen(plan, cur, path)
    for tag, conf, fl in res:
        print('SCREEN', tag, 'conflicts', conf, 'min_floor_mm', fl, flush=True)
    # 'goal' raises the whole floor to the seated-board height (+38 mm) which does not exist yet: informational only.
    if any(c for tag, c, _ in res if tag == 'scene'):
        sys.exit('SCREEN NOT CLEAN; no motion')
    if not a.go:
        print('screen clean; dry only (add --go)')
        r.finish('home_dry_clean')
        return
    ok, why = r.seg('park', path, accuracy=.02, trim=2)
    dev = float(np.max(np.abs(B.pose(r.state()['q']) - q0)))
    print('HOME ok=%s why=%s dev=%.4f grips=%s' % (ok, why, dev, r.state()['grips']), flush=True)
    r.finish('home_ok' if ok and dev < .02 else 'home_dev_%.4f' % dev)


if __name__ == '__main__':
    main()
