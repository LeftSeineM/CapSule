"""Board released in place near wp14 (right gripper reads ~0.656, left ~0.751): slow withdraw wp15 -> wp16, then park.
No grip command is sent. Dry by default; --live to send. Stops (arms still) on any failure.
Usage: python withdraw65_slow.py <scene_dir> <cx_mm> [--live]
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
sys.argv = ['board65_shots.py', scene] + ([] if live else ['--dry'])
ns = {'__name__': 'bs', '__file__': 'board65_shots.py'}
exec(compile(src[:cut], 'board65_shots.py', 'exec'), ns)
from align_servo import apply_offset

os.environ['TOWER_CX_MM'] = cx
r = ns['Runner'](scene, not live)
apply_offset(r)
pose, HOLD = ns['pose'], ns['HOLD']
if r.dry:
    r.sim = np.asarray(r.q[14], float).copy() + .05
    r.sim_g = [.751, .656]

reads = []
for _ in range(3):
    reads.append(list(r.state()['grips']))
    time.sleep(.3)
print('grip reads', np.round(reads, 3).tolist(), flush=True)
s = r.state()
g = list(s['grips'])
cur = pose(s['q'])
dev14 = float(np.max(np.abs(cur - r.q[14])))
print(f'withdraw start dev_vs_wp14={dev14:.4f} grips={np.round(g, 3).tolist()}', flush=True)
if dev14 > .2:
    r.stop('bad_mode', f'not near wp14 (dev {dev14:.3f})')
if min(g) < HOLD[1] + .05:
    r.stop('bad_mode', f'a gripper is still inside/near the hold window: {g}')

ok, why = r.seg('withdraw_slow', r.q[15:17], accuracy=.012)
print(f'withdraw_slow ok={ok} why={why} grips={np.round(r.state()["grips"], 3).tolist()}', flush=True)
if not r.dry:
    r.shot('withdrawn_wp16')
if not ok:
    r.finish(f'stopped:withdraw_slow_failed ({why}); board released, arms stopped')
    sys.exit(0)
ok, why = r.seg('park_slow', r.park)
print(f'park_slow  ok={ok} why={why}', flush=True)
r.finish('placed_released_parked' if ok else f'stopped:park_failed ({why}); board released')
