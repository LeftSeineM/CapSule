"""Held board at wp13 (current TOWER_CX_MM=<cx>): move ONLY the left hand by dx mm along world x (z and orientation held),
right hand untouched. No seat, no release. Dry by default; --live to send. Any failure: arms stop, grip kept.
Usage: python nudge65_left.py <scene_dir> <cx_mm> <dx_mm> [--live] [--segment]
  <cx_mm>: TOWER_CX_MM the robot is currently at (-10 after the paired +10 mm nudge)
  <dx_mm>: left hand shift, +x = same direction as the earlier +10.1 mm nudge (board forward)
"""
import os
import sys
import numpy as np
src = open('board65_shots.py', encoding='utf-8').read()
cut = src.index('ap = argparse.ArgumentParser')
if src[:cut].rstrip().splitlines()[-1].lstrip().startswith('if '):
    cut = src.rfind('\n', 0, src.rfind('\n', 0, cut)) + 1
scene, cx, dx = sys.argv[1], sys.argv[2], float(sys.argv[3])
live = '--live' in sys.argv
use_seg = '--segment' in sys.argv
sys.argv = ['board65_shots.py', scene] + ([] if live else ['--dry'])
ns = {'__name__': 'bs', '__file__': 'board65_shots.py'}
exec(compile(src[:cut], 'board65_shots.py', 'exec'), ns)
from align_servo import apply_offset, ik_shift

os.environ['TOWER_CX_MM'] = cx
r = ns['Runner'](scene, not live)
apply_offset(r)
q13 = np.asarray(r.q[13], float).copy()
pose, tcp_pair = ns['pose'], ns['tcp_pair']
if r.dry:
    r.sim = q13.copy(); r.sim_g = [.53, .48]
s = r.state()
g = s['grips']
cur = pose(s['q'])
dev = float(np.max(np.abs(cur - q13)))
print(f'left nudge start grips={np.round(g, 3).tolist()} dev_vs_wp13={dev:.4f} rad', flush=True)
if dev > .15:
    r.stop('bad_mode', f'not at wp13 (dev {dev:.3f})')
if not r._held(g):
    r.stop('bad_mode', f'not holding: {g}')
if abs(dx) > 12:
    r.stop('bad_mode', f'dx {dx} mm too large for one step')
target = cur.copy()
try:
    target[0] = ik_shift(r.chains[0], cur[0], np.array([dx / 1000, 0.0, 0.0]))
except RuntimeError as e:
    r.stop('bad_mode', f'left IK failed: {e}')
p0, p1 = tcp_pair(r.chains, cur), tcp_pair(r.chains, target)
move = (p1 - p0) * 1000
sep = ((p1[1] - p1[0]) - (p0[1] - p0[0])) * 1000
print('hand move mm L', np.round(move[0], 2).tolist(), 'R', np.round(move[1], 2).tolist(), flush=True)
print('sep change mm', np.round(sep, 2).tolist(), 'max dq rad', round(float(np.max(np.abs(target - cur))), 4), flush=True)
if float(np.max(np.abs(target[1] - cur[1]))) > 1e-9:
    r.stop('bad_mode', 'right arm would move')
if abs(float(np.linalg.norm(sep))) > abs(dx) + 1.5 or abs(move[0][2]) > 1.0 or float(np.max(np.abs(target - cur))) > .1:
    r.stop('bad_mode', 'left-only move not clean (z / separation / dq)')
route = np.array([cur, target])
if use_seg:
    ok, out = r.send('nudge', dict(kind='segment', side='both', speed=.05, path=route.tolist(), trim_rounds=1,
                                   accuracy_rad=.01, follow_limit_rad=.06, settle_s=.40))
else:
    interval = [max(ns['HOLD'][0], float(min(g)) - .019), min(ns['HOLD'][1], float(max(g)) + .019)]
    ok, out = r.send('nudge', dict(kind='paired', path=route.tolist(), chains=r.chains, grip=interval,
                                   speed_mps=ns['PAIRED_SPEED']['seat']))
s = r.state(); g2 = s['grips']
if not r.dry:
    p2 = tcp_pair(r.chains, pose(s['q']))
    print('measured hand move mm L', np.round((p2[0] - p0[0]) * 1000, 2).tolist(), 'R', np.round((p2[1] - p0[1]) * 1000, 2).tolist(), flush=True)
print(f'left nudge ok={ok} why={out} grips={np.round(g2, 3).tolist()} held={r._held(g2)}', flush=True)
r.finish('left_nudged_holding_stopped' if ok and r._held(g2) else f'hold_stop at left nudge ({out}); arms stopped, no release')
