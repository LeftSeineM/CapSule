"""Wrist-image servo that centres both open grippers on the board BEFORE any descent (reusable).

Idea: the head-camera plan can be several cm off in the closing direction. At the observation pose (wp01,
grippers open, ~37 mm above the board) each wrist camera sees the board between the fingers. The existing
detector (tower_signals.wood_alignment via grasp_align.screen_wrist_arm) gives center_px (board centre vs jaw
centre), gap_px and angle. This module:
  1. measures both arms;
  2. for an arm that fails the gate, moves it a small PROBE along its closing axis and measures the pixel change,
     which gives the sign and slope (px/mm) empirically, so no sign convention is assumed;
  3. applies clamped corrections along the closing axis (xy only, z and orientation held) until |center_px| is
     inside the gate or the round budget is used;
  4. never descends, never touches the grippers. The caller decides what to do next.
Gate numbers follow down.py (|center_px| < 24, gap_px > 10); the target is tighter (|center_px| < 12).
"""
import base64
import os
import sys

import cv2
import numpy as np

W = r'CONFIGURE_LOCAL_PATH'
for _p in (W + r'\.tmp\prove65-new0821\board', W + r'\.tmp\prove65-new0821'):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from paired_feedback_lean import fk as pfk  # noqa: E402

TOP_Z = 0.7529663844707614 + 0.02      # long board top (support_z + 20 mm)
CENTER_TARGET = 12.0                    # px, keep correcting above this
CENTER_GATE = 24.0                      # px, accepted
GAP_MIN = 10.0                          # px
PROBE_MM = 6.0
STEP_MAX_MM = 9.0
TOTAL_MAX_MM = 40.0
ROUNDS = 8
STEP_MAX_RAD = 0.12
LOW = np.array([-2.7925, 0., -2.7925, -1.5708, -1.5708, -1.9199])
HIGH = np.array([2.7925, 3.6652, 0., 1.5708, 1.5708, 1.9199])
SIDES = ('left', 'right')


def _vision():
    cwd = os.getcwd()
    os.chdir(W)
    try:
        from grasp_align import screen_wrist_arm
        from tower_signals import wood_alignment
    finally:
        os.chdir(cwd)
    return screen_wrist_arm, wood_alignment


def _vee(E):
    return np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]]) / 2.0


def ik_shift(chain, q, d_world, iters=12):
    """Joint vector that moves the TCP by d_world (m, world) with the same orientation. Damped least squares."""
    q = np.array(q, float)
    p0, _, R0 = pfk(chain, q)
    target = p0 + np.asarray(d_world, float)
    for _ in range(iters):
        p, J, R = pfk(chain, q)
        rv = _vee(R0 @ R.T)
        Jr = np.zeros((3, 6))
        for j in range(6):
            dq = np.zeros(6)
            dq[j] = 1e-5
            _, _, Rj = pfk(chain, q + dq)
            Jr[:, j] = _vee(Rj @ R.T) / 1e-5
        err = np.concatenate([target - p, rv])
        if np.linalg.norm(err[:3]) < 2e-5 and np.linalg.norm(err[3:]) < 2e-4:
            break
        A = np.vstack([J, Jr])
        q = q + A.T @ np.linalg.solve(A @ A.T + 1e-6 * np.eye(6), err)
    p, _, R = pfk(chain, q)
    pos_err = float(np.linalg.norm(target - p))
    rot_err = float(np.linalg.norm(_vee(R0 @ R.T)))
    if pos_err > 5e-4 or rot_err > 5e-3:
        raise RuntimeError(f'ik_shift not converged pos_err={pos_err * 1000:.2f}mm rot_err={rot_err:.4f}rad')
    return q


def measure(r, tag):
    screen_wrist_arm, wood_alignment = _vision()
    ob = r.post('/observe', {'views': ['head', 'left', 'right'], 'include_images': True}, 20)
    if not ob.get('ok'):
        r.stop('sdk_error', 'servo observe failed: ' + str(ob.get('error')))
    q12 = ob['state']['q']
    out = {}
    shots = r.dir / 'shots'
    shots.mkdir(exist_ok=True)
    for side in SIDES:
        fr = (ob.get('frames') or {}).get(side)
        if not fr:
            r.stop('servo_vision', f'no {side} wrist frame')
        raw = base64.b64decode(fr['base64'])
        (shots / f'servo_{tag}_{side}.jpg').write_bytes(raw)
        img = cv2.imdecode(np.frombuffer(raw, np.uint8), 1)
        cue = wood_alignment(img, True)
        scr = screen_wrist_arm({'image_bgr': img, 'joints': {'q': q12}}, side, 'long', TOP_Z)
        wf = scr.get('wrist_frame') or {}
        out[side] = dict(
            center=None if not cue else cue.get('center_px'),
            gap=None if not cue else cue.get('gap_px'),
            angle=None if not cue else cue.get('angle'),
            status=scr.get('status'),
            contact=(scr.get('contact_screen') or {}).get('status'),
            axis=wf.get('closing_axis_xy'),
        )
    r.note('servo_measure', tag=tag, meas=out)
    return out, np.asarray(q12, float).reshape(2, 6)


def fmt(m):
    def one(s):
        c = m[s]
        f = lambda v: 'None' if v is None else f'{v:+.1f}'
        return f'{s}: center={f(c["center"])} gap={f(c["gap"])} angle={f(c["angle"])} contact={c["contact"]}'
    return ' | '.join(one(s) for s in SIDES)


def is_ok(c, tight=False):
    if c['center'] is None or c['gap'] is None:
        return False
    return abs(c['center']) < (CENTER_TARGET if tight else CENTER_GATE) and c['gap'] > GAP_MIN


def _axis(c):
    a = np.array(list(c['axis'])[:2] + [0.0], float)
    return a / np.linalg.norm(a)


def _move(r, q_now, q_tgt, tag):
    d = float(np.max(np.abs(q_tgt - q_now)))
    if d > STEP_MAX_RAD:
        r.stop('servo_step', f'{tag}: joint step {d:.3f} rad > {STEP_MAX_RAD}')
    if np.any(q_tgt < LOW + .001) or np.any(q_tgt > HIGH - .001):
        r.stop('servo_limit', f'{tag}: target outside joint limits')
    ok, why = r.seg('servo', q_tgt[None], accuracy=.008, trim=2)
    if not ok:
        r.stop('servo_move', f'{tag}: {why}')


def servo(r):
    chains = r.chains
    if r.dry:
        q = np.asarray(r.sim, float).reshape(2, 6)
        for i, s in enumerate(SIDES):
            t = ik_shift(chains[i], q[i], np.array([PROBE_MM / 1000, 0, 0]))
            p0 = pfk(chains[i], q[i])[0]
            p1 = pfk(chains[i], t)[0]
            print(f'DRY servo {s}: {PROBE_MM}mm +x probe -> max joint step {np.max(np.abs(t - q[i])):.4f} rad, '
                  f'tcp shift {np.round((p1 - p0) * 1000, 2).tolist()} mm', flush=True)
        r.finish('servo_dry_ok')
        return
    st = r.state()
    g = st['grips']
    if not all(.68 < x < .82 for x in g):
        r.stop('bad_mode', f'servo needs open grippers, got {g}')
    q1 = np.asarray(r.q[1], float).reshape(2, 6)
    dev = float(np.max(np.abs(np.asarray(st['q'], float).reshape(2, 6) - q1)))
    if dev > .08:
        r.stop('bad_mode', f'servo expects the arms at wp01 (dev {dev:.3f} rad)')
    m, q = measure(r, 's0')
    print('servo s0   ' + fmt(m), flush=True)
    active = [s for s in SIDES if not is_ok(m[s])]
    if not active:
        print('servo: both arms already inside the gate, no move', flush=True)
        r.finish('servo_done_no_move')
        return
    cum = {s: 0.0 for s in SIDES}
    slope = {}
    # probe: small move along each failing arm's own closing axis to learn sign and px/mm
    tgt = q.copy()
    for i, s in enumerate(SIDES):
        if s in active:
            tgt[i] = ik_shift(chains[i], q[i], _axis(m[s]) * PROBE_MM / 1000)
            cum[s] += PROBE_MM
    _move(r, q, tgt, 'probe')
    m1, q1_ = measure(r, 's1')
    print('servo s1   ' + fmt(m1), flush=True)
    for s in active:
        if m[s]['center'] is None or m1[s]['center'] is None:
            r.stop('servo_vision', f'{s}: board not measurable after probe')
        sl = (m1[s]['center'] - m[s]['center']) / PROBE_MM
        slope[s] = sl
        print(f'servo slope {s}: {sl:+.2f} px/mm', flush=True)
        if not 0.5 <= abs(sl) <= 20.0:
            r.stop('servo_slope', f'{s}: probe slope {sl:+.2f} px/mm outside 1..20, not trusting it')
    m_cur, q_cur = m1, q1_
    for rd in range(ROUNDS):
        todo = [s for s in active if not is_ok(m_cur[s], tight=True)]
        if not todo:
            break
        tgt = q_cur.copy()
        applied = {}
        before = {s: m_cur[s]['center'] for s in SIDES}
        for i, s in enumerate(SIDES):
            if s not in todo:
                continue
            c = m_cur[s]['center']
            if c is None:
                r.stop('servo_vision', f'{s}: board lost during servo')
            need = float(np.clip(-c / slope[s], -STEP_MAX_MM, STEP_MAX_MM))
            cum[s] += need
            applied[s] = need
            if abs(cum[s]) > TOTAL_MAX_MM:
                r.stop('servo_total', f'{s}: cumulative correction {cum[s]:.1f} mm > {TOTAL_MAX_MM}')
            tgt[i] = ik_shift(chains[i], q_cur[i], _axis(m_cur[s]) * need / 1000)
            print(f'servo round {rd + 1} {s}: center {c:+.1f}px -> move {need:+.1f} mm (cum {cum[s]:+.1f})', flush=True)
        _move(r, q_cur, tgt, f'round{rd + 1}')
        m_cur, q_cur = measure(r, f's{rd + 2}')
        for s, mv in applied.items():
            c_new = m_cur[s]['center']
            if c_new is not None and before[s] is not None and abs(mv) >= 3.0:
                est = (c_new - before[s]) / mv
                if 0.5 <= abs(est) <= 20.0 and est * slope[s] > 0:
                    slope[s] = 0.5 * slope[s] + 0.5 * est
                    print(f'servo slope {s} updated: {slope[s]:+.2f} px/mm (measured {est:+.2f})', flush=True)
        print(f'servo s{rd + 2}   ' + fmt(m_cur), flush=True)
    good = all(is_ok(m_cur[s]) for s in SIDES)
    print(f'servo result: {"INSIDE GATE" if good else "NOT CONVERGED"}  cum_mm={ {k: round(v, 1) for k, v in cum.items()} }', flush=True)
    r.note('servo_result', good=good, meas=m_cur, cum_mm=cum)
    try:
        import json
        _offset_file(r).write_text(json.dumps(dict(q_final=np.asarray(q_cur).tolist(), q_wp01=np.asarray(r.q[1], float).reshape(2, 6).tolist(),
                                                    good=good, cum_mm=cum, t=__import__('time').time()), indent=1), encoding='utf-8')
    except Exception as e:
        print('servo offset not saved:', repr(e), flush=True)
    r.finish('servo_inside_gate' if good else 'servo_not_converged')


def _offset_file(r):
    return r.plan_file.parent / 'servo_offset.json'


def apply_offset(r):
    """Shift wp01 and wp02 of the loaded plan by the joint offset the wrist servo produced (same idea as paired())."""
    import json
    f = _offset_file(r)
    if not f.exists():
        r.stop('servo_offset', f'no {f.name} next to the plan; run --servo first')
    o = json.loads(f.read_text(encoding='utf-8'))
    delta = np.asarray(o['q_final'], float).reshape(2, 6) - np.asarray(o['q_wp01'], float).reshape(2, 6)
    old2 = np.asarray(r.q[2], float).reshape(2, 6).copy()
    for k in (1, 2):
        r.q[k] = np.asarray(r.q[k], float).reshape(2, 6) + delta
    for i, s in enumerate(SIDES):
        p_old = pfk(r.chains[i], old2[i])[0]
        p_new = pfk(r.chains[i], np.asarray(r.q[2], float).reshape(2, 6)[i])[0]
        dxy = float(np.linalg.norm((p_new - p_old)[:2])) * 1000
        dz = float((p_new - p_old)[2]) * 1000
        print(f'servo offset {s}: wp02 tcp shift xy={dxy:.1f} mm dz={dz:+.2f} mm (servo good={o.get("good")})', flush=True)
        r.note('servo_offset_applied', side=s, xy_mm=dxy, dz_mm=dz, good=o.get('good'))
        if abs(dz) > 4.0 or dxy > 45.0:
            r.stop('servo_offset', f'{s}: shifted wp02 off (xy {dxy:.1f} mm, dz {dz:+.2f} mm), not using it')


def apply_offset(r):  # noqa: F811  (supersedes the joint-space version above)
    """Servo result -> wp01 = servo final pose; wp02 = old wp02 translated by the same world XY shift (z and orientation held)."""
    import json
    f = _offset_file(r)
    if not f.exists():
        r.stop('servo_offset', f'no {f.name} next to the plan; run --servo first')
    o = json.loads(f.read_text(encoding='utf-8'))
    qf = np.asarray(o['q_final'], float).reshape(2, 6)
    q1o = np.asarray(o['q_wp01'], float).reshape(2, 6)
    q2o = np.asarray(r.q[2], float).reshape(2, 6).copy()
    q1n, q2n = qf.copy(), q2o.copy()
    ds = []
    for i, s in enumerate(SIDES):
        d = pfk(r.chains[i], qf[i])[0] - pfk(r.chains[i], q1o[i])[0]
        dxy = float(np.linalg.norm(d[:2])) * 1000
        dz1 = float(d[2]) * 1000
        ds.append(d)
        if dxy > 60.0 or abs(dz1) > 10.0:
            r.stop('servo_offset', f'{s}: servo shift too large/odd (xy {dxy:.1f} mm, dz {dz1:+.2f} mm)')
        try:
            q2n[i] = ik_shift(r.chains[i], q2o[i], np.array([d[0], d[1], 0.0]))
        except RuntimeError as e:
            r.stop('servo_offset', f'{s}: wp02 shift IK failed: {e}')
        dq = float(np.max(np.abs(q2n[i] - q2o[i])))
        p_old, p_new = pfk(r.chains[i], q2o[i])[0], pfk(r.chains[i], q2n[i])[0]
        dz2 = float((p_new - p_old)[2]) * 1000
        print(f'servo offset {s}: xy={dxy:.1f} mm wp01 dz={dz1:+.2f} wp02 dz={dz2:+.2f} mm max dq={dq:.3f} rad (servo good={o.get("good")})', flush=True)
        r.note('servo_offset_applied', side=s, xy_mm=dxy, dz1_mm=dz1, dz2_mm=dz2, good=o.get('good'))
        if abs(dz2) > 2.0 or dq > 0.9:
            r.stop('servo_offset', f'{s}: wp02 shift not clean (dz {dz2:+.2f} mm, dq {dq:.3f})')
    import os
    _cx = os.environ.get('TOWER_CX_MM')
    if _cx is not None:   # transfer/seat waypoints wp05..wp14: per-hand servo offset + common world-x shift (hand separation kept, wrist ~unchanged)
        for k in range(5, 15):
            qk = np.asarray(r.q[k], float).reshape(2, 6).copy()
            for i, s in enumerate(SIDES):
                try:
                    qk[i] = ik_shift(r.chains[i], qk[i], np.array([ds[i][0] + float(_cx) / 1000, ds[i][1], 0.0]))
                except RuntimeError as e:
                    r.stop('servo_offset', f'{s}: wp{k:02d} shift IK failed: {e}')
            r.q[k] = qk
        print(f'transfer/seat route shifted: per-hand servo offset + common world-x {float(_cx):+.1f} mm', flush=True)
    for k in (3, 4):   # lift waypoints: same world-XY translation, so the paired lift route keeps the hand separation
        qk = np.asarray(r.q[k], float).reshape(2, 6).copy()
        for i, s in enumerate(SIDES):
            try:
                qk[i] = ik_shift(r.chains[i], qk[i], np.array([ds[i][0], ds[i][1], 0.0]))
            except RuntimeError as e:
                r.stop('servo_offset', f'{s}: wp{k:02d} shift IK failed: {e}')
            if float(np.max(np.abs(qk[i] - np.asarray(r.q[k], float).reshape(2, 6)[i]))) > 0.9:
                r.stop('servo_offset', f'{s}: wp{k:02d} shift too large')
        r.q[k] = qk
    r.q[1], r.q[2] = q1n, q2n
