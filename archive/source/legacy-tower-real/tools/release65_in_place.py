"""Board resting on the posts near wp14 (seat stopped early with 'hold changed'): open the grippers IN PLACE, NO arm motion.
unload (0.56) -> release (0.77) -> verify open -> shot. Then stop; withdraw/park are a separate, later step.
Dry by default; --live to send.
Usage: python release65_in_place.py <scene_dir> <cx_mm> [--live]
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
pose, UNLOAD, OPEN = ns['pose'], ns['UNLOAD'], ns['OPEN']
if r.dry:
    r.sim = np.asarray(r.q[14], float).copy() + .05
    r.sim_g = [.51, .38]

reads = []
for _ in range(3):
    reads.append(list(r.state()['grips']))
    time.sleep(.3)
print('grip reads', np.round(reads, 3).tolist(), flush=True)
s = r.state()
g0 = list(s['grips'])
cur = pose(s['q'])
dev13 = float(np.max(np.abs(cur - r.q[13])))
dev14 = float(np.max(np.abs(cur - r.q[14])))
print(f'release-in-place start dev_vs_wp13={dev13:.4f} dev_vs_wp14={dev14:.4f} grips={np.round(g0, 3).tolist()}', flush=True)
if dev14 > .2:
    r.stop('bad_mode', f'not near wp14 (dev {dev14:.3f})')
if min(g0) < .25 or max(g0) > .62:
    r.stop('bad_mode', f'grips {g0} do not look like a held board')

for ph, rad in (('unload', UNLOAD), ('release', OPEN)):
    ok, why = r.grip(ph, rad)
    print(f'{ph:10s} ok={ok} why={why} grips={np.round(r.state()["grips"], 3).tolist()}', flush=True)
    if not ok:
        r.finish(f'stopped:{ph}_failed ({why}); arms still')
        sys.exit(0)
g2 = r.state()['grips']
open_ok = all(.68 < x < .82 for x in g2)
print(f'open check grips={np.round(g2, 3).tolist()} open={open_ok}', flush=True)
if not r.dry:
    r.shot('released_in_place')
r.finish('released_in_place_arms_still' if open_ok else f'stopped:not_open_after_release ({g2})')
