"""Held board at wp13 (after the left nudge): paired seat wp13->wp14, then unload, release (open), withdraw, park.
Dry by default; --live to send. Stops (arms still, no release) if the seat fails.
Usage: python seat65_from13.py <scene_dir> <cx_mm> [--live] [--seat-only]
  <cx_mm>: TOWER_CX_MM the robot is currently at (-10)
The grip window is NOT the fixed HOLD window here: the right gripper read 0.358 after the left nudge (below 0.444),
so the descent grip interval is built around the freshly measured grips (+-0.019, same margin as paired()).
"""
import os
import sys
import time
import numpy as np
src = open('board65_shots.py', encoding='utf-8').read()
cut = src.index('ap = argparse.ArgumentParser')
if src[:cut].rstrip().splitlines()[-1].lstrip().startswith('if '):
    cut = src.rfind('\n', 0, src.rfind('\n', 0, cut)) + 1
scene, cx = sys.argv[1], sys.argv[2]
live = '--live' in sys.argv
seat_only = '--seat-only' in sys.argv
sys.argv = ['board65_shots.py', scene] + ([] if live else ['--dry'])
ns = {'__name__': 'bs', '__file__': 'board65_shots.py'}
exec(compile(src[:cut], 'board65_shots.py', 'exec'), ns)
from align_servo import apply_offset

os.environ['TOWER_CX_MM'] = cx
r = ns['Runner'](scene, not live)
apply_offset(r)
pose, HOLD, OPEN, UNLOAD = ns['pose'], ns['HOLD'], ns['OPEN'], ns['UNLOAD']
if r.dry:
    r.sim = np.asarray(r.q[13], float).copy()
    r.sim_g = [.53, .48]

# 1) pure readback, no motion: three reads
reads = []
for _ in range(3):
    reads.append(list(r.state()['grips']))
    time.sleep(.3)
print('grip reads', np.round(reads, 3).tolist(), flush=True)
s = r.state()
g0 = list(s['grips'])
cur = pose(s['q'])
dev = float(np.max(np.abs(cur - r.q[13])))
print(f'seat start dev_vs_wp13={dev:.4f} rad grips={np.round(g0, 3).tolist()} held_window={r._held(g0)}', flush=True)
if dev > .15:
    r.stop('bad_mode', f'not at wp13 (dev {dev:.3f})')
if min(g0) < .25 or max(g0) > HOLD[1] + .05:
    r.stop('bad_mode', f'grips {g0} look like an empty or crushed hand, not holding the board')

# 2) paired descent wp13 -> wp14: same shifted route as paired('seat') but grip window centred on measured grips
route = r.q[[13, 14]].copy()
route = route + (cur - route[0])
route[0] = cur
interval = [max(.30, float(min(g0)) - .019), min(HOLD[1], float(max(g0)) + .019)]
print('seat grip interval', np.round(interval, 3).tolist(), 'route drop mm unknown to joint space; speed', ns['PAIRED_SPEED']['seat'], flush=True)
ok, why = r.send('seat', dict(kind='paired', path=route.tolist(), chains=r.chains, grip=interval,
                              speed_mps=ns['PAIRED_SPEED']['seat']))
s = r.state()
g1 = list(s['grips'])
dev14 = float(np.max(np.abs(pose(s['q']) - r.q[14])))
print(f'seat ok={ok} why={why} grips={np.round(g1, 3).tolist()} dev_vs_wp14={dev14:.4f}', flush=True)
r.shot('seated') if hasattr(r, 'shot') and not r.dry else None
if not ok:
    r.finish(f'hold_stop at seat ({why}); arms stopped, no release')
    sys.exit(0)
if seat_only:
    r.finish('seated_holding_stopped')
    sys.exit(0)

# 3) unload, release, verify open, withdraw, park (as finish_place, without its 'held' precondition)
for ph, rad in (('unload', UNLOAD), ('release', OPEN)):
    ok, why = r.grip(ph, rad)
    print(f'{ph:10s} ok={ok} why={why} grips={np.round(r.state()["grips"], 3).tolist()}', flush=True)
    if not ok:
        r.finish(f'stopped:{ph}_failed ({why})')
        sys.exit(0)
g2 = r.state()['grips']
if not all(.68 < x < .82 for x in g2):
    r.finish(f'stopped:not_open_after_release ({g2})')
    sys.exit(0)
ok, why = r.seg('withdraw', r.q[15:], accuracy=.012)
print(f'withdraw   ok={ok} why={why}', flush=True)
if not ok:
    r.finish(f'stopped:withdraw_failed ({why}); board released, grippers open')
    sys.exit(0)
ok, why = r.seg('park', r.park)
print(f'park       ok={ok} why={why}', flush=True)
r.finish('placed_released_parked' if ok else f'stopped:park_failed ({why}); board released')
