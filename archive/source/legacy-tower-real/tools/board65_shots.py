"""BOARD_BRIDGE (task 3/8) on robot 65 through the resident sdk65_lean service, posts used as measured.

  board65.py <snapshot_dir> --dry            (rjsj env) builds chains, checks paired feasibility, simulates
  board65.py <snapshot_dir> [--until P] [--from P]   live

Phases: open -> hover -> approach -> settle -> close -> grip_check -> lift -> transfer -> seat ->
unload -> release -> withdraw -> park.  Empty-hand moves: segment side=both.  Loaded moves: paired
(paired_feedback_lean; hand separation, hold interval and orientation enforced by the service).
Grip values follow 12-16 bridge25 (close .42, held .444-.56, unload .56, release .77).
Only whitelisted device stops end the run; a loaded deviation never opens the gripper in the air.
"""
import argparse
import base64
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent), str(HERE.parent / 'vendor')]
from tower.device import classify  # noqa: E402
from paired_feedback_lean import fk as pfk  # noqa: E402

W = Path(r'CONFIGURE_LOCAL_PATH')
PHASES = ['open', 'hover', 'approach', 'settle', 'close', 'grip_check', 'lift', 'transfer', 'seat',
          'unload', 'release', 'withdraw', 'park']
CLOSE, HOLD, UNLOAD, OPEN = .42, (.444, .56), .56, .77
SPEED = dict(servo=.10, hover=.30, approach=.20, withdraw=.14, park=.30, back=.20, peek=.20, withdraw_slow=.07, park_slow=.15)
PAIRED_IDX = dict(lift=[2, 3, 4], transfer=list(range(4, 13)), seat=[12, 13, 14])
PAIRED_SPEED = dict(lift=.044, transfer=.044, seat=.016)
LOW = np.array([-2.7925, 0., -2.7925, -1.5708, -1.5708, -1.9199])
HIGH = np.array([2.7925, 3.6652, 0., 1.5708, 1.5708, 1.9199])


def pose(q):
    return np.asarray(q, float).reshape(2, 6)


def tcp_pair(chains, pair):
    return np.array([pfk(c, q)[0] for c, q in zip(chains, pair)])


def paired_check(q, chains):
    ok, rep = True, {}
    for st, idx in PAIRED_IDX.items():
        r = q[idx]
        P = np.array([tcp_pair(chains, p) for p in r])
        rel = P[:, 0] - P[:, 1]
        drift = float(np.max(np.linalg.norm(rel - rel[0], axis=1)) * 1000)
        segs = np.linalg.norm(np.diff(P.mean(1), axis=0), axis=1) * 1000
        margin = float(np.min(np.minimum(r - (LOW + .001), (HIGH - .001) - r)))
        good = len(r) <= 15 and drift < 10 and segs.min() > 1 and segs.max() < 320 and margin > 0
        rep[st] = dict(points=len(r), sep_drift_mm=round(drift, 2), seg_mm=[round(float(x), 1) for x in segs],
                       joint_margin_rad=round(margin, 4), ok=bool(good))
        ok &= good
    return bool(ok), rep


def _offline_env():
    """sys.path + paramiko stub for the 12-16 offline helpers (idempotent, offline cv2 env only)."""
    import types
    m = W / '.tmp' / 'prove65-new0821'
    for p in [str(m), str(m.parent / 'cap_cv'), str(W / '成果展示' / 'Isaac_EX001搭塔'), str(W / '.tmp'),
              str(W / '.tmp' / 'sdk-tower')][::-1]:
        if p not in sys.path:
            sys.path.insert(0, p)
    # the helper import chain pulls in run_init65 -> paramiko (SSH), unused offline.
    sys.modules.setdefault('paramiko', types.ModuleType('paramiko'))


def build_chains():
    _offline_env()
    cwd = os.getcwd()
    os.chdir(W)
    try:
        from bridge_check import chains
        from robot import CAL
        out = chains()
        for i, c in enumerate(out):
            ok = (np.allclose(np.asarray(c['base'])[:3, 3], CAL['base'][i])
                  and np.allclose(np.asarray(c['fixed'])[:, :3, 3], CAL['links'])
                  and np.allclose(c['axes'], CAL['axes']) and np.allclose(c['tcp'], CAL['tcp']))
            print(f'chains[{i}] matches robot.CAL: {ok}', flush=True)
            if not ok:
                sys.exit('chains do not match calibration; not runnable')
        return out
    finally:
        os.chdir(cwd)


def park_path(start, q0, max_step=.6):
    """Joint-space interpolation withdraw-end -> home, each step <= max_step rad (excludes start)."""
    start, q0 = np.asarray(start, float), np.asarray(q0, float)
    n = max(1, int(np.ceil(float(np.max(np.abs(q0 - start))) / max_step)))
    return np.array([start + (q0 - start) * (j / n) for j in range(1, n + 1)])


def screen_park(plan, path):
    """Collision screen of the park path with the board already at its goal (offline env only)."""
    _offline_env()
    cwd = os.getcwd()
    os.chdir(W)
    try:
        import paths as P
        from newscene import arm_models
        scene = dict(plan['scene'])
        scene['long'] = dict(scene['long'], **plan['goal'])
        full = np.concatenate([np.asarray(plan['chosen']['q'], float)[-1:], path])
        r = P.screen(arm_models(), full, np.full((len(full), 2), .79),
                     dict(floor=scene['long']['support_z'], objects=scene), {'long', 'short', 'cap', 'right_edge'})
        return r['conflicts'], r.get('min_floor_mm')
    finally:
        os.chdir(cwd)


class Runner:
    def __init__(self, snap, dry):
        self.dry = dry
        self.plan_file = Path(snap) / 'board_plan.json'
        self.plan = json.loads(self.plan_file.read_text(encoding='utf-8'))
        ch = self.plan.get('chosen')
        if not ch:
            sys.exit('no collision-free board plan')
        self.q = np.asarray(ch['q'], float)
        self.q0 = pose(self.plan['q0'])
        if dry:
            if 'chains' not in self.plan:
                self.plan['chains'] = build_chains()
            ok, rep = False, {}
            for c in (self.plan.get('candidates') or [ch]):
                qc = np.asarray(c['q'], float)
                ok, rep = paired_check(qc, self.plan['chains'])
                print(f'candidate h={c["h"]} half={c["half"]} tilts={c["tilts"]}: paired ok={ok} '
                      f'transfer sep_drift={rep["transfer"]["sep_drift_mm"]}mm', flush=True)
                if ok:
                    self.plan['chosen'] = c
                    self.q = qc
                    break
            self.plan['paired_check'] = dict(ok=ok, stages=rep)
            if ok:
                pk = park_path(self.q[-1], self.q0)
                conf, fl = screen_park(self.plan, pk)
                print(f'park path: {len(pk)} pts, max step {float(np.max(np.abs(np.diff(np.concatenate([self.q[-1:], pk]), axis=0)))):.3f} rad, '
                      f'conflicts={conf or "none"} min_floor={fl}', flush=True)
                if conf:
                    ok = False
                    self.plan['paired_check']['ok'] = False
                else:
                    self.plan['park_path'] = pk.tolist()
            self.plan_file.write_text(json.dumps(self.plan, ensure_ascii=False, indent=1), encoding='utf-8')
            for k, v in rep.items():
                print('paired_check', k, v, flush=True)
            if not ok:
                print('PAIRED CHECK FAILED, not runnable', flush=True)
                sys.exit(5)
        elif not (self.plan.get('chains') and (self.plan.get('paired_check') or {}).get('ok') and self.plan.get('park_path')):
            sys.exit('run --dry first (chains / paired_check / park_path missing or failed)')
        else:
            self.q = np.asarray(self.plan['chosen']['q'], float)
        self.park = np.asarray(self.plan.get('park_path') or [self.q0], float).reshape(-1, 2, 6)
        self.chains = self.plan['chains']
        self.dir = W / '.tmp' / 'tower_v2' / 'runs' / (time.strftime('%m%d-%H%M%S') + '_board_long' + ('_dry' if dry else ''))
        self.dir.mkdir(parents=True, exist_ok=True)
        self.log = (self.dir / 'steps.jsonl').open('a', encoding='utf-8')
        self.ssh = None
        if not dry:
            from lean65 import connect, run
            self._run = run
            self.ssh = connect()
        self.sim, self.sim_g = self.q0.copy(), [.79, .79]

    def note(self, what, **f):
        self.log.write(json.dumps(dict(t=time.time(), kind=what, **f), ensure_ascii=False,
                                  default=lambda x: np.asarray(x).tolist()) + '\n')
        self.log.flush()

    def post(self, path, body, timeout=60):
        name = f'/tmp/v2req_{int(time.time() * 1000)}.json'
        with self.ssh.open_sftp() as s, s.open(name, 'wb') as w:
            w.write(json.dumps(body, allow_nan=False).encode())
        rc, out, err = self._run(self.ssh, f"curl -s --max-time {timeout} -X POST -H 'Content-Type: application/json' "
                                           f"--data-binary @{name} http://127.0.0.1:8770{path}; rm -f {name}", timeout + 10)
        try:
            return json.loads(out)
        except ValueError:
            return {'ok': False, 'error': f'no reply rc={rc} {err[-200:]}', 'state_error': True}

    def state(self):
        if self.dry:
            return dict(q=self.sim.ravel().tolist(), grips=list(self.sim_g))
        ob = self.post('/observe', {'views': ['head'], 'include_images': False}, 20)
        if not ob.get('ok'):
            self.stop('sdk_error', 'observe failed: ' + str(ob.get('error')))
        return ob['state']

    def stop(self, reason, detail):
        self.note('stop', reason=reason, detail=detail)
        print(f'STOP [{reason}] {detail}', flush=True)
        self.finish('stopped:' + reason)
        sys.exit(2)

    def finish(self, result):
        self.note('finish', result=result)
        (self.dir / 'result.json').write_text(json.dumps(dict(result=result), ensure_ascii=False), encoding='utf-8')
        if self.ssh:
            self.ssh.close()
        print('run dir', self.dir, '->', result, flush=True)

    def send(self, phase, cmd):
        self.note('request', phase=phase, command={k: v for k, v in cmd.items() if k != 'chains'})
        if self.dry:
            if cmd['kind'] in ('segment', 'paired'):
                self.sim = np.asarray(cmd['path'])[-1]
                print(f'DRY {phase:<9} {cmd["kind"]:<7} {len(cmd["path"])} pts', flush=True)
            else:
                g = cmd['radians']
                self.sim_g = [g if g > .5 else .50] * 2
                print(f'DRY {phase:<9} grip    radians={g}', flush=True)
            return True, None
        r = self.post('/execute', cmd, 120)
        self.note('receipt', phase=phase, reply=r)
        self.shot(phase + ('_ok' if r.get('ok') else '_FAIL'))
        res = r.get('residual_rad')
        ok = bool(r.get('ok')) and r.get('outcome') in ('settled', 'done', None)
        if not ok and r.get('ok') and r.get('outcome') == 'unsettled' and res is not None:
            lim = .035 if phase in ('park', 'withdraw') else .012 if phase == 'approach' else .02 if phase == 'servo' else 0
            if float(res) < lim:
                ok = True
                self.note('accept_unsettled', phase=phase, residual=res)
        print(f'{phase:<10} ok={r.get("ok")} outcome={r.get("outcome")} residual={res} '
              f'grips={r.get("actual_grips") or r.get("grips")} t={r.get("elapsed_s")} err={r.get("error")}', flush=True)
        if ok:
            return True, None
        verdict, what = classify(str(r.get('error') or r.get('outcome')), 'state_error' not in r)
        if verdict == 'stop':
            self.stop(what, str(r.get('error')))
        return False, what

    def shot(self, tag):
        if self.dry:
            return
        try:
            self.nshot = getattr(self, 'nshot', 0) + 1
            d = self.dir / 'shots'
            d.mkdir(exist_ok=True)
            ob = self.post('/observe', {'views': ['head', 'left', 'right'], 'include_images': True}, 20)
            base = f'{self.nshot:02d}_{tag}'
            if not ob.get('ok'):
                self.note('shot_failed', tag=tag, error=str(ob.get('error')))
                return
            for k, v in (ob.get('frames') or {}).items():
                (d / f'{base}_{k}.jpg').write_bytes(base64.b64decode(v['base64']))
            (d / f'{base}.json').write_text(json.dumps(dict(tag=tag, t=time.time(), state=ob.get('state')), ensure_ascii=False), encoding='utf-8')
            self.note('shot', tag=tag, file=base)
        except Exception as e:
            self.note('shot_failed', tag=tag, error=repr(e))

    def seg(self, phase, targets, accuracy=.025, trim=0):
        st = pose(self.state()['q'])
        path = np.concatenate([st[None], np.asarray(targets, float).reshape(-1, 2, 6)])
        step = float(np.max(np.abs(np.diff(path, axis=0))))
        if step > 1.5:
            # same straight joint-space segment, just sent in smaller steps (device rejects a single step > 1.95 rad)
            parts = [path[0]]
            for a_, b_ in zip(path[:-1], path[1:]):
                n_ = max(1, int(np.ceil(float(np.max(np.abs(b_ - a_))) / 1.5)))
                parts += [a_ + (b_ - a_) * (j_ / n_) for j_ in range(1, n_ + 1)]
            path = np.array(parts)
            step = float(np.max(np.abs(np.diff(path, axis=0))))
        if step > 1.95:
            self.stop('command_rejected', f'{phase}: joint step {step:.3f} rad')
        return self.send(phase, dict(kind='segment', side='both', speed=SPEED.get(phase, .20), path=path.tolist(),
                                     trim_rounds=trim, accuracy_rad=accuracy, follow_limit_rad=.12, settle_s=.30))

    def paired(self, phase):
        s = self.state()
        g = s['grips']
        idx = PAIRED_IDX[phase]
        if phase == 'seat' and getattr(self, 'seat_end', None) is not None:
            idx = [i for i in idx if i <= self.seat_end]   # partial seat: stop above the table first
        if phase == 'seat' and getattr(self, 'seat_start', None) is not None:
            idx = [i for i in idx if i >= self.seat_start]   # resume the seat descent from a waypoint above the table
        route = self.q[idx].copy()
        dev = float(np.max(np.abs(pose(s['q']) - route[0])))
        self.note('paired_start', phase=phase, start_dev=dev, grips=g)
        if phase in PAIRED_IDX:
            # keep the measured hand separation: shift the whole route by the measured-minus-plan joint offset
            # (offline check 12-17: drift 0.41 mm vs 10.08 mm when only route[0] was replaced)
            route = route + (pose(s['q']) - route[0])
        route[0] = pose(s['q'])
        interval = [max(HOLD[0], float(min(g)) - .019), min(HOLD[1], float(max(g)) + .019)]
        return self.send(phase, dict(kind='paired', path=route.tolist(), chains=self.chains, grip=interval,
                                     speed_mps=PAIRED_SPEED[phase]))

    def grip(self, phase, rad):
        return self.send(phase, dict(kind='grip', side='both', radians=rad, settle_s=.42))

    def _held(self, g):
        return all(HOLD[0] < x < HOLD[1] for x in g)

    def lift_check(self):
        """Holding board at wp02: paired lift wp02->wp04 (46 mm), stop, verify hold. No transfer."""
        if self.dry:
            self.sim = np.asarray(self.q[2], float).copy()
            self.sim_g = [.53, .50]
        s = self.state()
        g0 = s['grips']
        dev = float(np.max(np.abs(pose(s['q']) - self.q[2])))
        self.note('lift_start', state=s, dev=dev)
        print(f'lift start dev_vs_wp02={dev:.4f} rad grips={np.round(g0, 3).tolist()}', flush=True)
        print('lift start per-joint dev L/R:', np.round(pose(s['q']) - self.q[2], 4).tolist(), flush=True)
        if dev > .04:                                  # paired route starts from the measured pose anyway
            self.stop('bad_mode', f'not at wp02 (dev {dev:.3f} rad)')
        if not self._held(g0):
            self.stop('bad_mode', f'not holding: {g0}')
        ok, why = False, None
        for t in range(3):
            ok, why = self.paired('lift')
            if ok:
                break
            self.note('deviation', phase='lift', dev=why, attempt=t)
            print(f'deviation at lift: {why} (attempt {t + 1})', flush=True)
            if not self._held(self.state()['grips']):
                break                                  # grip lost: never resend, never release
        s = self.state()
        g = s['grips']
        held = self._held(g)
        drift = float(np.max(np.abs(np.asarray(g, float) - np.asarray(g0, float))))
        dev4 = float(np.max(np.abs(pose(s['q']) - self.q[4])))
        self.note('lift_check', grips=g, held=held, drift=drift, dev_vs_wp04=dev4)
        print(f'lift_check grips={np.round(g, 3).tolist()} drift={drift:.3f} held={held} '
              f'dev_vs_wp04={dev4:.4f}', flush=True)
        if not ok:
            self.finish(f'hold_stop at lift ({why}); arms stopped, no release')
        elif not held:
            self.finish('lift_lost_grip; arms stopped, no release')
        else:
            self.finish('lifted_holding_stopped')

    def transfer_check(self):
        """Holding board at wp04: paired transfer wp04->wp12 (route shifted by measured offset), stop, verify hold. No seat."""
        if self.dry:
            self.sim = np.asarray(self.q[4], float).copy()
            self.sim_g = [.53, .50]
        s = self.state()
        g0 = s['grips']
        dev = float(np.max(np.abs(pose(s['q']) - self.q[4])))
        self.note('transfer_start', state=s, dev=dev)
        print(f'transfer start dev_vs_wp04={dev:.4f} rad grips={np.round(g0, 3).tolist()}', flush=True)
        if dev > .04:
            self.stop('bad_mode', f'not at wp04 (dev {dev:.3f} rad)')
        if not self._held(g0):
            self.stop('bad_mode', f'not holding: {g0}')
        ok, why = self.paired('transfer')
        if not ok:
            self.note('deviation', phase='transfer', dev=why)
            print(f'deviation at transfer: {why}', flush=True)
        s = self.state()
        g = s['grips']
        held = self._held(g)
        dev12 = float(np.max(np.abs(pose(s['q']) - self.q[12])))
        self.note('transfer_check', grips=g, held=held, dev_vs_wp12=dev12)
        print(f'transfer_check grips={np.round(g, 3).tolist()} held={held} dev_vs_wp12={dev12:.4f}', flush=True)
        if not ok:
            self.finish(f'hold_stop at transfer ({why}); arms stopped, no release')
        elif not held:
            self.finish('transfer_lost_grip; arms stopped, no release')
        else:
            self.finish('transferred_holding_stopped')

    def seat_check(self):
        """Holding board at wp12: paired seat wp12->wp14 (route shifted by measured offset), stop, verify. No release."""
        if self.dry:
            self.sim = np.asarray(self.q[12], float).copy()
            self.sim_g = [.53, .48]
        s = self.state()
        g0 = s['grips']
        dev = float(np.max(np.abs(pose(s['q']) - self.q[getattr(self, 'seat_start', None) or 12])))
        self.note('seat_start', state=s, dev=dev)
        print(f'seat start dev_vs_wp12={dev:.4f} rad grips={np.round(g0, 3).tolist()}', flush=True)
        if dev > .04:
            self.stop('bad_mode', f'not at wp12 (dev {dev:.3f} rad)')
        if not self._held(g0):
            self.stop('bad_mode', f'not holding: {g0}')
        ok, why = self.paired('seat')
        if not ok:
            self.note('deviation', phase='seat', dev=why)
            print(f'deviation at seat: {why}', flush=True)
        s = self.state()
        g = s['grips']
        held = self._held(g)
        dev14 = float(np.max(np.abs(pose(s['q']) - self.q[14])))
        self.note('seat_check', grips=g, held=held, dev_vs_wp14=dev14)
        print(f'seat_check grips={np.round(g, 3).tolist()} held={held} dev_vs_wp14={dev14:.4f}', flush=True)
        self.finish('seated_holding_stopped' if ok else f'hold_stop at seat ({why}); arms stopped, no release')

    def finish_place(self):
        """Board seated near wp14 (held): unload, release, verify open, withdraw (q[15:]), park. Stops on any failure."""
        s = self.state()
        g = s['grips']
        dev = float(np.max(np.abs(pose(s['q']) - self.q[14])))
        self.note('finish_start', state=s, dev=dev)
        print(f'finish start dev_vs_wp14={dev:.4f} rad grips={np.round(g, 3).tolist()}', flush=True)
        if dev > .05:
            self.stop('bad_mode', f'not at wp14 (dev {dev:.3f} rad)')
        if not self._held(g):
            self.stop('bad_mode', f'not holding: {g}')
        for ph, rad in (('unload', UNLOAD), ('release', OPEN)):
            ok, why = self.grip(ph, rad)
            print(f'{ph:10s} ok={ok} why={why} grips={np.round(self.state()["grips"], 3).tolist()}', flush=True)
            if not ok:
                self.finish(f'stopped:{ph}_failed ({why})')
                return
        g2 = self.state()['grips']
        if not all(.68 < x < .82 for x in g2):
            self.finish(f'stopped:not_open_after_release ({g2})')
            return
        ok, why = self.seg('withdraw', self.q[15:], accuracy=.012)
        print(f'withdraw   ok={ok} why={why}', flush=True)
        if not ok:
            self.finish(f'stopped:withdraw_failed ({why}); board released, grippers open')
            return
        ok, why = self.seg('park', self.park)
        print(f'park       ok={ok} why={why}', flush=True)
        self.finish('placed_released_parked' if ok else f'stopped:park_failed ({why}); board released')

    def finish_tail(self):
        """Board released, grippers open, withdraw stopped on following error: finish withdraw to wp16 slowly, then park."""
        s = self.state()
        g = s['grips']
        self.note('tail_start', state=s)
        print(f'tail start grips={np.round(g, 3).tolist()}', flush=True)
        if not all(.68 < x < .82 for x in g):
            self.stop('bad_mode', f'grippers not open: {g}')
        ok, why = self.seg('withdraw_slow', self.q[16:17], accuracy=.012)
        print(f'withdraw_slow ok={ok} why={why}', flush=True)
        if not ok:
            self.finish(f'stopped:withdraw_slow_failed ({why}); board released, grippers open')
            return
        ok, why = self.seg('park_slow', self.park)
        print(f'park_slow  ok={ok} why={why}', flush=True)
        self.finish('placed_released_parked' if ok else f'stopped:park_failed ({why}); board released')

    def lower_release(self):
        """Fallback: board in hand on wp02..wp04 -> paired descend to wp02, open, rise to wp01."""
        if self.dry:
            self.sim = np.asarray(self.q[4], float).copy()
            self.sim_g = [.53, .50]
        s = self.state()
        g = s['grips']
        cur = pose(s['q'])
        d = {i: float(np.max(np.abs(cur - self.q[i]))) for i in (2, 3, 4)}
        self.note('lower_start', state=s, devs=d)
        print(f'lower start devs={ {k: round(v, 4) for k, v in d.items()} } grips={np.round(g, 3).tolist()}', flush=True)
        if min(d.values()) > .05:
            self.stop('bad_mode', f'not on lift line (devs {d})')
        if d[2] > .012:
            route = [cur, self.q[3], self.q[2]] if d[4] < d[3] else [cur, self.q[2]]
            interval = [max(HOLD[0], float(min(g)) - .019), min(HOLD[1], float(max(g)) + .019)]
            ok, why = self.send('lower', dict(kind='paired', path=np.stack(route).tolist(), chains=self.chains,
                                              grip=interval, speed_mps=.016))
            print(f'lower      ok={ok} why={why} (-> wp02)', flush=True)
            if not ok:
                self.finish(f'hold_stop at lower ({why}); board held, arms stopped')
                return
        ok, why = self.grip('release', OPEN)
        if not ok:
            self.finish(f'stopped:release_failed ({why})')
            return
        ok, why = self.seg('back', self.q[1:2])
        print(f'back       ok={ok} why={why} (wp02 -> wp01, open)', flush=True)
        self.finish('lowered_released_at_wp01' if ok else 'stopped:back_failed')

    def release_here(self):
        """Board resting on the table near wp02 (never lifted): open in place with NO arm motion, rise empty to wp01."""
        if self.dry:
            self.sim = np.asarray(self.q[2], float).copy() + .02
            self.sim_g = [.53, .50]
        s = self.state()
        g = s['grips']
        cur = pose(s['q'])
        d2 = float(np.max(np.abs(cur - self.q[2])))
        d4 = float(np.max(np.abs(cur - self.q[4])))
        self.note('release_here_start', state=s, dev_vs_wp02=d2, dev_vs_wp04=d4)
        print(f'release_here start dev_vs_wp02={d2:.4f} dev_vs_wp04={d4:.4f} grips={np.round(g, 3).tolist()}',
              flush=True)
        if d2 > .05:
            self.stop('bad_mode', f'not near wp02 (dev {d2:.3f} rad)')
        if d4 < .3:
            self.stop('bad_mode', f'too close to wp04, board may be lifted (dev {d4:.3f} rad)')
        if not self._held(g):
            self.stop('bad_mode', f'not holding: {g}')
        ok, why = self.grip('release', OPEN)
        print(f'release    ok={ok} why={why} (in place, arms still)', flush=True)
        if not ok:
            self.finish(f'stopped:release_failed ({why})')
            return
        g2 = self.state()['grips']
        self.note('release_here_open', grips=g2)
        if not all(.68 < x < .82 for x in g2):
            self.finish(f'stopped:not_open_after_release ({g2})')
            return
        ok, why = self.seg('back', self.q[1:2])
        print(f'back       ok={ok} why={why} (near wp02 -> wp01, open)', flush=True)
        self.finish('released_here_at_wp01' if ok else 'stopped:back_failed')

    def retreat_home(self):
        """Reverse of hover+peek: wp01 -> wp00 -> home, grippers open, no contact (paths already screened)."""
        if self.dry:
            self.sim = np.asarray(self.q[1], float).copy()
        s = self.state()
        cur = pose(s['q'])
        q1, q2 = np.asarray(self.q[1], float), np.asarray(self.q[2], float)
        fr = np.linspace(0, .7, 71)
        devs = [float(np.max(np.abs(cur - (q1 + f * (q2 - q1))))) for f in fr]
        kk = int(np.argmin(devs))
        dev = devs[kk]
        self.retreat_frac = float(fr[kk])
        print(f'retreat nearest point on wp01->wp02: frac={self.retreat_frac:.2f}', flush=True)
        g = s['grips']
        self.note('retreat_start', state=s, dev=dev)
        print(f'retreat start dev_vs_wp01={dev:.4f} rad grips={np.round(g, 3).tolist()}', flush=True)
        if dev > .025:
            self.stop('bad_mode', f'not at wp01 of active plan (dev {dev:.3f} rad)')
        if not all(.68 < x < .82 for x in g):
            self.stop('bad_mode', f'grippers not open: {g}')
        back = [self.q[0], self.q0] if self.retreat_frac < .02 else [self.q[1], self.q[0], self.q0]
        ok, why = self.seg('back', np.stack(back))
        self.note('retreat', ok=ok, why=why)
        print(f'retreat    ok={ok} why={why} (wp01 -> wp00 -> home)', flush=True)
        self.finish('retreat_done' if ok else 'stopped:retreat_failed')

    def rehome(self):
        """Tiny high-accuracy correction onto home itself (grippers open), so the strict start check passes."""
        if self.dry:
            self.sim = np.asarray(self.q0, float).copy() + .02
        s = self.state()
        dev = float(np.max(np.abs(pose(s['q']) - self.q0)))
        g = s['grips']
        self.note('rehome_start', state=s, dev=dev)
        print(f'rehome start dev_vs_home={dev:.4f} rad grips={np.round(g, 3).tolist()}', flush=True)
        if dev > .05:
            self.stop('bad_mode', f'too far from home for a trim (dev {dev:.3f} rad)')
        if not all(.68 < x < .82 for x in g):
            self.stop('bad_mode', f'grippers not open: {g}')
        ok, why = self.seg('back', self.q0[None], accuracy=.008, trim=2)
        dev2 = float(np.max(np.abs(pose(self.state()['q']) - self.q0)))
        self.note('rehome', ok=ok, why=why, dev_after=dev2)
        print(f'rehome     ok={ok} why={why} dev_after={dev2:.4f} rad', flush=True)
        self.finish('rehome_done' if ok and dev2 <= .02 else 'stopped:rehome_failed')
        if not (ok and dev2 <= .02):
            sys.exit(2)

    def settle_hover(self):
        """Close the wrist residual at wp00 in place (grippers open, ~75 mm above the board)."""
        if self.dry:
            self.sim = np.asarray(self.q[0], float).copy() + .03
        s = self.state()
        dev = float(np.max(np.abs(pose(s['q']) - self.q[0])))
        g = s['grips']
        self.note('settle_hover_start', state=s, dev=dev)
        print(f'settle_hover start dev_vs_wp00={dev:.4f} rad grips={np.round(g, 3).tolist()}', flush=True)
        if dev > .05:
            self.stop('bad_mode', f'too far from wp00 for an in-place trim (dev {dev:.3f} rad)')
        if not all(.68 < x < .82 for x in g):
            self.stop('bad_mode', f'grippers not open: {g}')
        ok, why = self.seg('hover', self.q[0:1], accuracy=.008, trim=2)
        dev2 = float(np.max(np.abs(pose(self.state()['q']) - self.q[0])))
        self.note('settle_hover', ok=ok, why=why, dev_after=dev2)
        print(f'settle_hover ok={ok} why={why} dev_after={dev2:.4f} rad', flush=True)
        good = ok and dev2 <= .025
        self.finish('settle_hover_done' if good else 'stopped:settle_hover_failed')
        if not good:
            sys.exit(2)

    def rise_open(self):
        """Grippers open, arms near wp02 (no board in hand): rise to wp01 along the screened segment."""
        if self.dry:
            self.sim = np.asarray(self.q[2], float).copy() + .02
            self.sim_g = [.75, .74]
        s = self.state()
        g = s['grips']
        d2 = float(np.max(np.abs(pose(s['q']) - self.q[2])))
        self.note('rise_open_start', state=s, dev_vs_wp02=d2)
        print(f'rise_open start dev_vs_wp02={d2:.4f} grips={np.round(g, 3).tolist()}', flush=True)
        if d2 > .05:
            self.stop('bad_mode', f'not near wp02 (dev {d2:.3f} rad)')
        if not all(.68 < x < .82 for x in g):
            self.stop('bad_mode', f'grippers not open: {g}')
        ok, why = self.seg('back', self.q[1:2], accuracy=.008, trim=2)
        print(f'rise_open  ok={ok} why={why} (wp02 -> wp01, open)', flush=True)
        self.finish('rise_open_done' if ok else 'stopped:rise_open_failed')
        if not ok:
            sys.exit(2)

    def peek_frac(self, f):
        """From wp01, descend a fraction f toward wp02 along the screened approach segment. Grippers open, no close."""
        if not 0 < f <= .7:
            self.stop('bad_mode', f'peek fraction {f} outside (0, 0.7]')
        q1, q2 = np.asarray(self.q[1], float), np.asarray(self.q[2], float)
        if self.dry:
            self.sim = q1.copy()
        s = self.state()
        dev = float(np.max(np.abs(pose(s['q']) - q1)))
        g = s['grips']
        self.note('peek_frac_start', state=s, dev=dev, frac=f)
        print(f'peek_frac start dev_vs_wp01={dev:.4f} rad grips={np.round(g, 3).tolist()} frac={f}', flush=True)
        if dev > .025:
            self.stop('bad_mode', f'not at wp01 of active plan (dev {dev:.3f} rad)')
        if not all(.68 < x < .82 for x in g):
            self.stop('bad_mode', f'grippers not open: {g}')
        tgt = q1 + f * (q2 - q1)
        ok, why = self.seg('peek', tgt[None], accuracy=.008, trim=2)
        dev2 = float(np.max(np.abs(pose(self.state()['q']) - tgt)))
        self.note('peek_frac', ok=ok, why=why, dev_after=dev2, target=tgt.tolist())
        print(f'peek_frac  ok={ok} why={why} dev_after={dev2:.4f} rad (grippers open)', flush=True)
        good = ok and dev2 <= .015
        self.finish('peek_frac_done' if good else 'stopped:peek_frac_failed')
        if not good:
            sys.exit(2)

    def grasp_here(self):
        """From a point on wp01->wp02 (>=30%, up to wp02 itself), descend to wp02, settle, close, verify hold. No lift."""
        q1, q2 = np.asarray(self.q[1], float), np.asarray(self.q[2], float)
        if self.dry:
            self.sim = q1 + .55 * (q2 - q1)
        s = self.state()
        cur = pose(s['q'])
        fr = np.linspace(0, 1.0, 101)
        devs = [float(np.max(np.abs(cur - (q1 + f * (q2 - q1))))) for f in fr]
        kk = int(np.argmin(devs))
        dev, f0 = devs[kk], float(fr[kk])
        g = s['grips']
        self.note('grasp_start', state=s, dev=dev, frac=f0)
        print(f'grasp start frac={f0:.2f} dev={dev:.4f} rad grips={np.round(g, 3).tolist()}', flush=True)
        if dev > .025 or f0 < .3:
            self.stop('bad_mode', f'not on wp01->wp02 below 30% (frac {f0:.2f}, dev {dev:.3f})')
        if not all(.68 < x < .82 for x in g):
            self.stop('bad_mode', f'grippers not open: {g}')
        ok, why = self.seg('approach', q2[None], accuracy=.008, trim=2)
        print(f'approach   ok={ok} why={why} (wp02)', flush=True)
        if not ok:
            # unsettled only (no contact signal): accept if both fingertip heights are at the planned wp02 height
            curz = tcp_pair(self.chains, pose(self.state()['q']))[:, 2]
            plnz = tcp_pair(self.chains, q2)[:, 2]
            dzs = [round(float(a - b) * 1000, 2) for a, b in zip(curz, plnz)]
            devq = float(np.max(np.abs(pose(self.state()['q']) - q2)))
            okz = all(-2.0 <= d <= 5.5 for d in dzs) and devq <= .03
            self.note('approach_unsettled_check', dz_mm=dzs, dev=devq, accepted=okz, why=why)
            print(f'approach unsettled: tcp dz vs wp02 L/R={dzs} mm dev={devq:.4f} rad -> {"accept" if okz else "STOP"}', flush=True)
            if not okz:
                self.finish('stopped:grasp_approach_failed'); sys.exit(2)
        still = 0.
        for _ in range(4):
            a = pose(self.state()['q'])
            time.sleep(0 if self.dry else .3)
            b = pose(self.state()['q'])
            still = float(np.max(np.abs(a - b)))
            if still < .003:
                break
        print(f'settle |dq|={still:.4f}', flush=True)
        # height gate: close only once both hands are at the planned grasp pose wp02 (that pose fixes the height);
        # centering is a goal, not a limit, so no pixel/mm centering test here.
        cur2 = pose(self.state()['q'])
        reach = float(np.max(np.abs(cur2 - q2)))
        tz = [round(float(x), 4) for x in tcp_pair(self.chains, cur2)[:, 2]]
        self.note('close_gate', reach_dev=reach, tcp_z=tz)
        print(f'close gate: dev_vs_wp02={reach:.4f} rad tcp_z={tz}', flush=True)
        if reach > .025:
            self.finish('stopped:not_at_grasp_height (no close)'); sys.exit(2)
        ok, why = self.grip('close', CLOSE)
        g = self.state()['grips']
        held = ok and all(HOLD[0] < x < HOLD[1] for x in g)
        self.note('grasp_check', grips=g, held=held)
        print(f'grip_check {np.round(g, 3).tolist()} (held window {HOLD}) held={held}', flush=True)
        if not held:
            self.grip('release', OPEN)
            self.finish('stopped:grasp_miss'); sys.exit(2)
        self.finish('grasped_holding_no_lift')

    def expected(self, frm):
        if frm == 'hover' and getattr(self, 'peek', False):
            return self.q[0]   # peek resumes from the hover waypoint (wp00) itself
        if frm in ('open', 'hover'):
            return self.q0
        if frm == 'approach':
            return self.q[0]
        sys.exit(f'--from {frm} not supported (open, hover, approach)')

    def go(self, until, frm):
        last = PHASES.index(until) if until else len(PHASES) - 1
        if self.dry and frm:
            self.sim = np.asarray(self.expected(frm), float).copy()
        s = self.state()
        dev = float(np.max(np.abs(pose(s['q']) - self.expected(frm or 'open'))))
        g = s['grips']
        self.note('start', state=s, dev=dev, frm=frm, chosen={k: v for k, v in self.plan['chosen'].items() if k != 'q'})
        print(f'start from={frm or "open"} dev={dev:.4f} rad grips={np.round(g, 3).tolist()}', flush=True)
        resume_hover = bool(getattr(self, 'peek', False)) and frm == 'hover'
        # resuming at wp00: accept what the hover segment itself accepted (seg accuracy .025)
        tol = .025 if resume_hover else .02
        if dev > tol:
            self.stop('bad_mode', f'start pose differs from plan by {dev:.3f} rad')
        if not all(x < .03 or .68 < x < .82 for x in g):
            self.stop('bad_mode', f'grippers not empty/open: {g}')
        k, tries, loaded_tries, appr_retry = (PHASES.index(frm) if frm else 0), 0, 0, False
        while k <= last:
            ph = PHASES[k]
            ok, why = True, None
            if ph == 'open':
                if min(self.state()['grips']) < .68:
                    ok, why = self.grip(ph, OPEN)
            elif ph == 'hover':
                if resume_hover:
                    ok, why = True, None   # already at wp00, do not resend
                else:
                    ok, why = self.seg(ph, self.q[0:1], trim=2)
                if ok and getattr(self, 'peek', False):
                    # observation stop: descend only to wp01 (~37 mm above board top), grippers open, no contact
                    ok, why = self.seg('peek', self.q[1:2], accuracy=.008, trim=2)
                    self.note('peek', ok=ok, why=why)
                    print(f'peek       ok={ok} why={why} (wp01, grippers open)', flush=True)
                    self.finish('stopped_after:peek' if ok else 'stopped:peek_failed')
                    return
            elif ph == 'approach':
                ok, why = self.seg(ph, self.q[2:3] if appr_retry else self.q[1:3], accuracy=.008, trim=2)
            elif ph == 'settle':
                for _ in range(4):
                    a = pose(self.state()['q'])
                    time.sleep(0 if self.dry else .3)
                    b = pose(self.state()['q'])
                    still = float(np.max(np.abs(a - b)))
                    if still < .003:
                        break
                self.note('settle', still=still)
                print(f'settle |dq|={still:.4f}', flush=True)
            elif ph == 'close':
                ok, why = self.grip(ph, CLOSE)
            elif ph == 'grip_check':
                g = self.state()['grips']
                self.note('grip_check', grips=g)
                print(f'grip_check {np.round(g, 3).tolist()} (held window {HOLD})', flush=True)
                if not all(HOLD[0] < x < HOLD[1] for x in g):
                    ok, why = False, 'grasp_miss'
            elif ph in PAIRED_IDX:
                ok, why = self.paired(ph)
            elif ph == 'unload':
                ok, why = self.grip(ph, UNLOAD)
            elif ph == 'release':
                ok, why = self.grip(ph, OPEN)
            elif ph == 'withdraw':
                ok, why = self.seg(ph, self.q[15:], accuracy=.012)
            elif ph == 'park':
                ok, why = self.seg(ph, self.park)
            if ok:
                k += 1
                appr_retry = False
                continue
            self.note('deviation', phase=ph, dev=why)
            print(f'deviation at {ph}: {why}', flush=True)
            if ph in PAIRED_IDX:                       # board in hand: never release in the air
                loaded_tries += 1
                if loaded_tries > 2:
                    self.finish(f'hold_stop at {ph} ({why}); board still held, arms stopped')
                    return
                continue                               # resend remaining path from current pose
            tries += 1
            if tries > 3:
                if ph in ('approach', 'close', 'grip_check'):
                    if ph != 'approach':
                        self.grip('safe_open', OPEN)
                    self.seg('back', self.q[0:1])
                self.finish(f'safe_stop after {why} at {ph}')
                return
            if ph in ('close', 'grip_check'):
                self.grip('reopen', OPEN)
                self.seg('back', self.q[1:2])
                k = PHASES.index('approach')
            elif ph == 'approach':
                appr_retry = True
        self.finish('done' if last == len(PHASES) - 1 else f'stopped_after:{PHASES[last]}')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('snap')
    ap.add_argument('--dry', action='store_true')
    ap.add_argument('--until', choices=PHASES)
    ap.add_argument('--from', dest='frm', choices=PHASES)
    ap.add_argument('--peek', action='store_true', help='after hover, descend only to wp01 and stop (no contact)')
    ap.add_argument('--servo', action='store_true', help='at wp01, grippers open: wrist-image centring of both arms on the board, no descent')
    ap.add_argument('--servo-offset', dest='servo_offset', action='store_true', help='shift wp01/wp02 by the saved wrist-servo offset before --peek-frac/--grasp')
    ap.add_argument('--retreat', action='store_true', help='from wp01 go back wp00 -> home (grippers open)')
    ap.add_argument('--rehome', action='store_true', help='tiny accurate trim onto home (grippers open)')
    ap.add_argument('--settle-hover', dest='settle_hover', action='store_true',
                    help='in-place accurate trim onto wp00 (grippers open)')
    ap.add_argument('--peek-frac', dest='peek_frac', type=float, default=None,
                    help='from wp01 descend this fraction toward wp02 (grippers open, max 0.7)')
    ap.add_argument('--rise-open', dest='rise_open', action='store_true', help='open grippers, near wp02: rise to wp01')
    ap.add_argument('--grasp', action='store_true', help='from peek-frac point: wp02, settle, close, verify; no lift')
    ap.add_argument('--lift', action='store_true', help='holding at wp02: paired lift to wp04, stop, verify')
    ap.add_argument('--transfer', action='store_true', help='holding at wp04: paired transfer to wp12, stop, verify; no seat')
    ap.add_argument('--seat-end', dest='seat_end', type=int, default=None, help='with --seat: last waypoint index to reach (13 = stop above table)')
    ap.add_argument('--seat-start', dest='seat_start', type=int, default=None, help='with --seat: first waypoint index (13 = resume from above the table)')
    ap.add_argument('--finish-place', dest='finish_place', action='store_true', help='board seated near wp14: unload, release, withdraw, park')
    ap.add_argument('--finish-tail', dest='finish_tail', action='store_true', help='after released+withdraw stopped: slow withdraw to wp16 then park')
    ap.add_argument('--seat', action='store_true', help='holding at wp12: paired seat to wp14, stop, verify; no release')
    ap.add_argument('--lower-release', dest='lower_release', action='store_true',
                    help='fallback: descend to wp02 holding, open, back to wp01')
    ap.add_argument('--release-here', dest='release_here', action='store_true',
                    help='board resting on table near wp02: open in place (no arm motion), rise to wp01')
    a = ap.parse_args()
r = Runner(a.snap, a.dry); r.peek = a.peek; r.seat_end = a.seat_end; r.seat_start = a.seat_start
if a.servo_offset:
    from align_servo import apply_offset
    apply_offset(r)
if a.servo:
    from align_servo import servo
    servo(r)
elif a.retreat:
    r.retreat_home()
elif a.rehome:
    r.rehome()
elif a.settle_hover:
    r.settle_hover()
elif a.peek_frac is not None:
    r.peek_frac(a.peek_frac)
elif a.rise_open:
    r.rise_open()
elif a.grasp:
    r.grasp_here()
elif a.lift:
    r.lift_check()
elif a.transfer:
    r.transfer_check()
elif a.seat:
    r.seat_check()
elif a.finish_place:
    r.finish_place()
elif a.finish_tail:
    r.finish_tail()
elif a.lower_release:
    r.lower_release()
elif a.release_here:
    r.release_here()
else:
    r.go(a.until, a.frm)
