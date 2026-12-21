"""Held board at wp13 (reached with TOWER_CX_MM=-20): paired in-place nudge by the difference between wp13 re-solved
at NEW cx and at the OLD cx, added to the measured pose (hand separation kept). No seat, no release.
Usage: python nudge65.py <scene_dir> <old_cx_mm> <new_cx_mm> [--live]
"""
import os
import sys
import numpy as np
src = open('board65_shots.py', encoding='utf-8').read()
cut = src.index('ap = argparse.ArgumentParser')
if src[:cut].rstrip().splitlines()[-1].lstrip().startswith('if '):
    cut = src.rfind('\n', 0, src.rfind('\n', 0, cut)) + 1
scene, old_cx, new_cx = sys.argv[1], sys.argv[2], sys.argv[3]
live = '--live' in sys.argv
sys.argv = ['board65_shots.py', scene] + ([] if live else ['--dry'])
ns = {'__name__': 'bs', '__file__': 'board65_shots.py'}
exec(compile(src[:cut], 'board65_shots.py', 'exec'), ns)
from align_servo import apply_offset


def wp13(cx, dry=True):
    os.environ['TOWER_CX_MM'] = cx
    rr = ns['Runner'](scene, dry)
    apply_offset(rr)
    return rr, np.asarray(rr.q[13], float).copy()


r, q_old = wp13(old_cx, not live)
_, q_new = wp13(new_cx, True)
pose, tcp_pair = ns['pose'], ns['tcp_pair']
if r.dry:
    r.sim = q_old.copy(); r.sim_g = [.53, .48]
s = r.state()
g = s['grips']
cur = pose(s['q'])
dev = float(np.max(np.abs(cur - q_old)))
print(f'nudge start grips={np.round(g, 3).tolist()} dev_vs_old_wp13={dev:.4f} rad', flush=True)
if dev > .15:
    r.stop('bad_mode', f'not at old wp13 (dev {dev:.3f})')
if not r._held(g):
    r.stop('bad_mode', f'not holding: {g}')
target = cur + (q_new - q_old)
p0, p1 = tcp_pair(r.chains, cur), tcp_pair(r.chains, target)
sep0, sep1 = p0[1] - p0[0], p1[1] - p1[0]
move = (p1 - p0) * 1000
print('hand move mm L', np.round(move[0], 1).tolist(), 'R', np.round(move[1], 1).tolist(), flush=True)
print('sep change mm', np.round((sep1 - sep0) * 1000, 2).tolist(), 'max dq rad', round(float(np.max(np.abs(target - cur))), 3), flush=True)
if float(np.linalg.norm(sep1 - sep0)) > 0.002:
    r.stop('bad_mode', 'separation would change > 2 mm')
route = np.array([cur, target])
interval = [max(ns['HOLD'][0], float(min(g)) - .019), min(ns['HOLD'][1], float(max(g)) + .019)]
ok, out = r.send('nudge', dict(kind='paired', path=route.tolist(), chains=r.chains, grip=interval, speed_mps=ns['PAIRED_SPEED']['seat']))
s = r.state(); g2 = s['grips']
print(f'nudge ok={ok} why={out} grips={np.round(g2, 3).tolist()} held={r._held(g2)}', flush=True)
r.finish('nudged_holding_stopped' if ok and r._held(g2) else f'hold_stop at nudge ({out}); arms stopped, no release')
