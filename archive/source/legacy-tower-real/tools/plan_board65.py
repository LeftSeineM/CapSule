"""Offline, read-only: plan the dual-arm long-board bridge (task 3/8) onto the two base posts AS MEASURED.

  plan_board65.py <snapshot_dir>
Posts are used where they stand (no goal snapping). Search grid follows 12-16 paths.check_board
(h, half-span, tilt), but returns the joint path and also screens home->hover for both arms.
Reports how far each board end overlaps its post top. No robot connection, no motion.
Exit 3 if no collision-free plan, exit 4 if support overlap < 15 mm.
"""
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
import paths as P  # noqa: E402  (split, plan_arm, screen via newscene)
from newscene import inventory, decode_depth, arm_models  # noqa: E402
from tower_offline import relative_goal, task, support_geometry  # noqa: E402
import robot as _robot  # noqa: E402  (same module object paths.plan_arm / follow_right use)

MIN_OVERLAP_MM = 15.0   # now a warning only, not an exit (2026-12-17: no unevidenced hard gates)
# Collision policy (user, 2026-12-17): only the table and the two base posts (gripper must not press down
# onto them) are checked; every other object is ignored; arm-arm contact is left to the vendor's detection.
IGNORE = {'long', 'short', 'cap', 'right_edge'}
J6_MAX = 1.65  # rad, wrist roll; bridge25.py refuses |j6| > 1.735 at execution


def clamp_j6(limit):
    """Tighten j6 IK bounds for this process only (robot.py on disk untouched).
    robot.solve reads the module-global LIMIT at call time and pads it by 0.025."""
    lim = np.array(_robot.LIMIT, float)
    assert lim.shape == (2, 6), lim.shape
    lim[0, 5] = max(lim[0, 5], -(limit + .025))
    lim[1, 5] = min(lim[1, 5], limit + .025)
    _robot.LIMIT = lim
    print(f'j6 IK bounds -> [{lim[0, 5] + .025:.3f}, {lim[1, 5] - .025:.3f}] rad')


def unit(v):
    v = np.asarray(v, float)[:2]
    return v / np.linalg.norm(v)


TILTS = [24, 32, 18, 40, 48]
HALVES = [.105, .090, .120]


def follow_right(ql, qr):
    """Rigid-board follower: right TCP pose = left TCP pose @ (left->right relative pose at grasp wp02),
    for lift/transfer/seat (wp03..wp14); withdraw lifts straight up from the follower's seat pose."""
    from robot import fk as rfk, solve as rsolve
    ql, out = np.asarray(ql, float), np.array(qr, float)
    pl, rl = rfk(0, ql[2])
    pr, rr = rfk(1, out[2])
    dp, dr = rl.T @ (pr - pl), rl.T @ rr
    seed = out[2]

    def step(k, pos, rot):
        nonlocal seed
        q = rsolve(1, pos, rot, seed)
        if np.max(np.abs(q - seed)) > .76:
            raise ValueError('joint branch changed (follower)')
        out[k] = q
        seed = q

    for k in range(3, 15):
        p, r = rfk(0, ql[k])
        step(k, p + r @ dp, r @ dr)
    p14, r14 = rfk(1, out[14])
    for k, dz in ((15, .048), (16, .10)):
        step(k, p14 + np.array([0., 0., dz]), r14)
    return out


def main(snap, bias=None, same_tilt=False, follow=False, no_turn=False, goal_shift=0.0):
    snap = Path(snap)
    # per-arm world-frame xy correction of the commanded grasp point (m), measured by wrist jaw-centre check.
    # Applied to BOTH source and goal grasp points so a constant arm-side bias cancels at pick and at seat.
    bias = np.zeros((2, 2)) if bias is None else np.asarray(bias, float).reshape(2, 2)
    print(f'grasp bias (world xy, mm): left={np.round(bias[0]*1000,1).tolist()} right={np.round(bias[1]*1000,1).tolist()}'
          f'  same_tilt={same_tilt}  follow={follow}')
    clamp_j6(J6_MAX)
    floor, objs = inventory((snap / 'head.jpg').read_bytes(), decode_depth((snap / 'depth.bin').read_bytes()))
    st = json.loads((snap / 'observe.json').read_text(encoding='utf-8'))['state']
    q0 = np.asarray(st['q'], float).reshape(2, 6)
    scene = P.split(objs)
    lb, rb, b = scene['left_base'], scene['right_base'], scene['long']
    span = float(np.linalg.norm(np.subtract(lb['center'], rb['center'])) * 1000)
    print(f'floor {floor:.4f}  left_base {np.round(lb["center"],3).tolist()}  right_base {np.round(rb["center"],3).tolist()}  span {span:.0f}mm')
    print(f'long src {np.round(b["center"],3).tolist()} axis {np.round(b["axis"],3).tolist()}')
    goal = relative_goal(task()[2], scene)
    tgt = dict(b, **goal)
    fp = bool(support_geometry(tgt, [lb, rb], 6.))
    gc, ga = np.asarray(goal['center'][:2], float), unit(goal['axis'])
    if no_turn:
        # keep the board's current yaw: paired_check measures the separation VECTOR, so any yaw turn
        # during transfer adds sep * angle of drift. Re-check supports with the unturned axis.
        src_ax = unit(b['axis']) * np.sign(b['axis'][1] or 1)
        print(f'no_turn: goal axis {np.round(ga, 4).tolist()} -> source axis {np.round(src_ax, 4).tolist()} '
              f'(turn removed {np.degrees(np.arctan2(*ga[::-1]) - np.arctan2(*src_ax[::-1])):+.2f} deg)')
        ga = src_ax
        goal = dict(goal, axis=[float(ga[0]), float(ga[1])])
        tgt = dict(b, **goal)
        fp = bool(support_geometry(tgt, [lb, rb], 6.))
    if goal_shift:
        # seat the board shifted along world x (toward the robot if negative): the far end of transfer
        # is the reach limit once the grasp bias is applied. Supports / overlap are re-checked below.
        gc = gc + np.array([goal_shift, 0.])
        c = list(goal['center'])
        goal = dict(goal, center=[float(gc[0]), float(gc[1])] + c[2:])
        tgt = dict(b, **goal)
        fp = bool(support_geometry(tgt, [lb, rb], 6.))
        print(f'goal_shift: world x {goal_shift*1000:+.1f} mm -> goal center {np.round(gc, 4).tolist()} support_ok={fp}')
    half_len = float(b['dims'][0]) / 2
    over = {}
    for k, post in (('left', lb), ('right', rb)):
        pc = np.asarray(post['center'][:2], float)
        s = float((pc - gc) @ ga)
        end = half_len - abs(s)                       # board beyond the post centre
        post_half = float(post['dims'][1]) / 2        # 19 mm post half-width along board axis
        over[k] = dict(post_offset_along_mm=s * 1000, end_beyond_center_mm=end * 1000,
                       overlap_on_top_mm=min(2 * post_half, end + post_half) * 1000,
                       lateral_mm=float((pc - gc) @ np.array([-ga[1], ga[0]]) * 1000))
    print('goal center', np.round(gc, 3).tolist(), 'axis', np.round(ga, 3).tolist(), 'support_geometry ok', fp)
    for k, v in over.items():
        print(f'  {k} post: ' + '  '.join(f'{a}={x:.1f}' for a, x in v.items()))
    arms = arm_models()
    source = unit(b['axis']) * np.sign(b['axis'][1] or 1)
    turn = np.arctan2(*ga[::-1]) - np.arctan2(*source[::-1])
    best = None
    cands = []

    used_flip = {}

    def one(i, sign, tilt, half, h):
        # parallel gripper is symmetric under a 180 deg j6 turn: try flip=+1 first, then -1
        for flip in (1, -1):
            try:
                qs = P.plan_arm(i, np.r_[np.asarray(b['center'][:2], float) + source * sign * half + bias[i], b['support_z'] + h],
                                np.r_[gc + ga * sign * half + bias[i], goal['support_z'] + h + .0018],
                                source, tilt, flip, .15, True, turn)
            except ValueError:
                continue
            used_flip[(i, tilt, half, h)] = flip
            return qs
        return None

    for h in [.021, .023]:
        for half in HALVES:
            combos = []
            if follow:
                rights = {}
                for tl in TILTS:
                    ql = one(0, 1, tl, half, h)
                    if ql is None:
                        continue
                    for tr in TILTS:
                        if tr not in rights:
                            rights[tr] = one(1, -1, tr, half, h)
                        if rights[tr] is None:
                            continue
                        try:
                            combos.append(([ql, follow_right(ql, rights[tr])], [tl, tr]))
                        except ValueError as e:
                            print(f'  h={h} half={half} tilts=[{tl}, {tr}] follower failed: {e}')
                            continue
                        break
            elif same_tilt:
                for tilt in TILTS:
                    pp = [one(i, s, tilt, half, h) for i, s in enumerate([1, -1])]
                    if all(x is not None for x in pp):
                        combos.append((pp, [tilt, tilt]))
            else:
                paths, tilts = [], []
                for i, sign in enumerate([1, -1]):
                    for tilt in TILTS:
                        qs = one(i, sign, tilt, half, h)
                        if qs is not None:
                            paths.append(qs); tilts.append(tilt); break
                if len(paths) == 2:
                    combos.append((paths, tilts))
            if not combos:
                print(f'  h={h} half={half}: IK failed (same_tilt={same_tilt})')
                continue
            for paths, tilts in combos:
                q = np.stack(paths, axis=1)
                j6 = float(np.max(np.abs(q[..., 5])))
                if j6 > J6_MAX + 1e-6:
                    print(f'  h={h} half={half} tilts={tilts} rejected: max|j6|={j6:.3f} > {J6_MAX}')
                    continue
                n = len(q)
                hover = np.stack([q0, q[0]])
                plan_st = [('hover', hover, [.79, .79]), ('approach', q[[0, 1, 2]], [.79] * 3), ('close', q[[2, 2]], [.79, .48]),
                           ('lift', q[[2, 3, 4]], [.48] * 3), ('transfer', q[4:13], [.48] * 9), ('seat', q[[12, 13, 14]], [.48] * 3),
                           ('release', q[[14, 14]], [.48, .79]), ('withdraw', q[14:], [.79] * (n - 14))]
                stages, bad = {}, []
                for name, qq, w in plan_st:
                    r = P.screen(arms, qq, np.repeat(np.asarray(w)[:, None], 2, axis=1),
                                 dict(floor=b['support_z'], objects=scene), IGNORE)
                    stages[name] = dict(conflicts=r['conflicts'], min_floor_mm=r.get('min_floor_mm'))
                    if r['conflicts']:
                        bad.append(name)
                print(f'  h={h} half={half} tilts={tilts} waypoints={n} conflicts={bad or "none"}')
                if not bad:
                    cands.append(dict(h=h, half=half, tilts=tilts, flips=[used_flip.get((k, t, half, h)) for k, t in enumerate(tilts)], max_j6=j6, q=q.tolist(), stages=stages))
                    if best is None:
                        best = cands[-1]
    out = snap / 'board_plan.json'
    out.write_text(json.dumps(dict(scene=scene, q0=q0.tolist(), grips=list(st['grips']), goal=goal, support_ok=fp,
                                   grasp_bias=bias.tolist(),
                                   overlap=over, span_mm=span, chosen=best, candidates=cands), ensure_ascii=False, indent=1,
                              default=lambda x: np.asarray(x).tolist()), encoding='utf-8')
    print('written', out)
    if best is None:
        print('NO COLLISION-FREE BOARD PLAN'); sys.exit(3)
    print(f'chosen h={best["h"]} half={best["half"]} tilts={best["tilts"]} flips={best.get("flips")} max|j6|={best["max_j6"]:.3f}')
    if min(v['overlap_on_top_mm'] for v in over.values()) < MIN_OVERLAP_MM:
        print('WARNING: support overlap below 15 mm (recorded only, not a stop)')


if __name__ == '__main__':
    bz = None
    pos = [a for a in sys.argv[1:] if not a.startswith('--')]
    gs = 0.0
    for a in sys.argv[1:]:
        if a.startswith('--tilts='):
            TILTS[:] = [int(x) for x in a[len('--tilts='):].split(',')]
        elif a.startswith('--halves='):
            HALVES[:] = [float(x) for x in a[len('--halves='):].split(',')]
        elif a.startswith('--goal-shift='):
            gs = float(a[len('--goal-shift='):]) / 1000
        elif a.startswith('--j6-max='):
            J6_MAX = float(a[len('--j6-max='):])
    print(f'search tilts={TILTS} halves={HALVES} j6_max={J6_MAX}')
    if len(pos) > 1:   # bias lx,ly,rx,ry in mm
        bz = np.array([float(x) for x in pos[1].split(',')]) / 1000
    main(pos[0], bz, '--same-tilt' in sys.argv, '--follow' in sys.argv, '--no-turn' in sys.argv, gs)
