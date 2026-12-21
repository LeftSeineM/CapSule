"""COLUMN_PLACE on robot 65 through the resident sdk65_lean service (one session, no re-launch).

  column65.py <snapshot_dir> left|right [--dry] [--until PHASE]

Sequence (12-16 post/transfer/unload order): open -> hover -> approach -> close -> grip_check ->
lift -> carry -> seat -> unload -> release -> withdraw -> park.
Paths come from <snapshot_dir>/base_plan.json (plan_bases65.py). Only whitelisted device stops end
the run (tower.device.classify); a missed grasp re-opens, backs out and re-approaches within the
params.yaml regrasp budget. Every request/receipt goes to .tmp/tower_v2/runs/<ts>/steps.jsonl.
"""
import argparse
import base64
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from lean65 import W, connect, run  # noqa: E402
from tower.device import classify  # noqa: E402

PHASES = ['open', 'hover', 'approach', 'close', 'grip_check', 'lift', 'carry', 'seat',
          'unload', 'release', 'withdraw', 'park']
SPEED = dict(hover=.15, approach=.08, lift=.06, carry=.12, seat=.06, withdraw=.10, park=.20, back=.08)  # slow variant 2026-12-17: user asked for slower motion
HOLD = (.255, .43)
CLOSE_STEPS = [.62, .24]   # coarse first step to .62, then a continuous ramp to .24 (see ramp()); same final target .24
RAMP_S = 3.0               # duration of the soft close ramp .62 -> .24
RAMP_DT = 0.25             # n = RAMP_S/RAMP_DT = 12 steps; the server's own >=0.1s settle + readback (~0.3s/step) paces them, so no extra sleep


def pose(q):
    return np.asarray(q, float).reshape(2, 6)


def pair(arm_rows, other, i):
    a = np.stack([arm_rows, np.tile(other, (len(arm_rows), 1))], axis=1)
    return a if i == 0 else a[:, ::-1]


class Runner:
    def __init__(self, snap, side, dry):
        self.side, self.i, self.dry = side, int(side == 'right'), dry
        plan = json.loads((Path(snap) / 'base_plan.json').read_text(encoding='utf-8'))
        chosen = plan['plans'][side + '_base']['chosen']
        if not chosen:
            sys.exit(f'no collision-free plan for {side}_base')
        self.qs = np.asarray(chosen['q'], float)
        self.tilt = chosen['tilt']
        self.q0 = pose(plan['q0'])
        params = (HERE.parent / 'config' / 'params.yaml').read_text(encoding='utf-8')
        self.regrasp = 3
        for line in params.splitlines():
            if line.strip().startswith('regrasp:'):
                self.regrasp = int(line.split(':')[1].split('#')[0])
        self.dir = W / '.tmp' / 'tower_v2' / 'runs' / (time.strftime('%m%d-%H%M%S') + f'_{side}_base' + ('_dry' if dry else ''))
        self.dir.mkdir(parents=True, exist_ok=True)
        self.log = (self.dir / 'steps.jsonl').open('a', encoding='utf-8')
        self.ssh = None if dry else connect()
        self.sim = self.q0.copy()
        self.sim_g = [0.79, 0.79]

    def note(self, kind, **f):
        self.log.write(json.dumps(dict(t=time.time(), kind=kind, **f), ensure_ascii=False, default=lambda x: np.asarray(x).tolist()) + '\n')
        self.log.flush()

    def post(self, path, body, timeout=60):
        name = f'/tmp/v2req_{int(time.time()*1000)}.json'
        with self.ssh.open_sftp() as s, s.open(name, 'wb') as w:
            w.write(json.dumps(body, allow_nan=False).encode())
        rc, out, err = run(self.ssh, f"curl -s --max-time {timeout} -X POST -H 'Content-Type: application/json' "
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

    def send(self, phase, cmd):
        self.note('request', phase=phase, command=cmd)
        if self.dry:
            if cmd['kind'] == 'segment':
                self.sim = np.asarray(cmd['path'])[-1]
            else:
                g = cmd['radians']
                self.sim_g[self.i] = g if g > .5 else max(.30, g)   # pretend a post is held when closing
            print(f'DRY {phase:<10} {cmd["kind"]:<7} ' + (f'{len(cmd["path"])} pts speed={cmd["speed"]}' if cmd['kind'] == 'segment' else f'radians={cmd["radians"]}'), flush=True)
            return True, None
        r = self.post('/execute', cmd, 90)
        self.note('receipt', phase=phase, reply=r)
        ok = r.get('ok') and r.get('outcome') in ('settled', 'done', None)
        res = r.get('residual_rad')
        if (not ok and r.get('ok') and r.get('outcome') == 'unsettled' and phase in ('park', 'withdraw')
                and res is not None and float(res) < .035):
            ok = True   # within home tolerance (0.035 rad, M30 SOP); not a deviation
            self.note('accept_unsettled', phase=phase, residual=res)
        print(f'{phase:<10} ok={r.get("ok")} outcome={r.get("outcome")} residual={r.get("residual_rad")} '
              f'grips={r.get("actual_grips")} t={r.get("elapsed_s")} err={r.get("error")}', flush=True)
        if phase != 'close' or cmd.get('radians') in (CLOSE_STEPS[0], CLOSE_STEPS[-1]):
            self.shot(phase + ('_ok' if ok else '_FAIL') + (f"_g{cmd['radians']}" if cmd['kind'] == 'grip' else ''))
        if ok:
            return True, None
        verdict, what = classify(str(r.get('error') or r.get('outcome')), 'state_error' not in r)
        if verdict == 'stop':
            self.stop(what, str(r.get('error')))
        return False, what

    def shot(self, tag):
        """Per-phase evidence: head + wrist jpgs and the joint/grip state, saved under <run>/shots/. Never blocks motion."""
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
        except Exception as e:  # screenshots are evidence only
            self.note('shot_failed', tag=tag, error=repr(e))

    def seg(self, phase, targets, guard=None):
        s = self.state()
        st = pose(s['q'])
        path = pair(np.vstack([st[self.i], np.atleast_2d(targets)]), st[1 - self.i], self.i)
        step = float(np.max(np.abs(np.diff(path[:, self.i], axis=0))))
        if step > 1.95:
            self.stop('command_rejected', f'{phase}: joint step {step:.3f} rad')
        cmd = dict(kind='segment', side=self.side, speed=SPEED[phase if phase in SPEED else 'back'],
                   path=path.tolist(), trim_rounds=0, accuracy_rad=.025, follow_limit_rad=.12, settle_s=.26)
        if guard:
            cmd['grip'] = guard
        return self.send(phase, cmd)

    def grip(self, phase, rad):
        return self.send(phase, dict(kind='grip', side=self.side, radians=rad))

    def ramp(self, phase, g0, g1, dur=RAMP_S, dt=RAMP_DT):
        """Soft close: cosine ease-in/out micro-steps, all sent by ONE shell loop on the robot host
        (no ssh/sftp round trip per step, no settle wait between steps), so the jaw moves continuously."""
        n = max(2, int(round(dur / dt)))
        vals = [g0 + (g1 - g0) * (1 - np.cos(np.pi * k / n)) / 2 for k in range(1, n + 1)]
        self.note('ramp', phase=phase, g0=g0, g1=g1, dur=dur, n=n)
        if self.dry:
            self.sim_g[self.i] = max(.30, g1)
            print(f'DRY {phase:<10} ramp {g0}->{g1} in {dur}s, {n} steps', flush=True)
            return
        lines = []
        for v in vals:
            body = json.dumps(dict(kind='grip', side=self.side, radians=round(float(v), 4), settle_s=0.0))
            lines.append(f"curl -s --max-time 5 -o /dev/null -X POST -H 'Content-Type: application/json' "
                         f"-d '{body}' http://127.0.0.1:8770/execute; sleep {dt}")
        rc, out, err = run(self.ssh, '\n'.join(lines), dur + n * 0.3 + 20)
        print(f'{phase:<10} ramp {g0}->{g1} {n} steps over {dur}s rc={rc}', flush=True)

    def finish(self, result):
        self.note('finish', result=result)
        (self.dir / 'result.json').write_text(json.dumps(dict(result=result, side=self.side, tilt=self.tilt),
                                                         ensure_ascii=False), encoding='utf-8')
        if self.ssh:
            self.ssh.close()
        print('run dir', self.dir, '->', result, flush=True)

    def expected(self, frm):
        """Full 2x6 pose the robot should be in before phase `frm` (only safe resume points)."""
        ref = self.q0.copy()
        if frm in ('open', 'hover'):
            return ref
        if frm == 'approach':
            ref[self.i] = self.qs[0]
            return ref
        if frm == 'park':
            ref[self.i] = self.qs[0]     # arm parked at hover after a safe back-out, gripper open
            return ref
        sys.exit(f'--from {frm} not supported (resume points: open, hover, approach, park)')

    def go(self, until, frm=None):
        last = PHASES.index(until) if until else len(PHASES) - 1
        s = self.state()
        q, g = pose(s['q']), s['grips'][self.i]
        if self.dry and frm:
            self.sim = self.expected(frm)
            q = self.sim.copy()
        dev = float(np.max(np.abs(q - self.expected(frm or 'open'))))
        self.note('start', state=s, plan_dev=dev, tilt=self.tilt, frm=frm)
        print(f'start: side={self.side} tilt={self.tilt} from={frm or "open"} q dev vs expected {dev:.4f} rad grip={g:.3f}', flush=True)
        if dev > .02:
            self.stop('bad_mode', f'start pose differs from plan by {dev:.3f} rad; re-snap and re-plan')
        if frm in ('approach',) and not (.68 < g < .82) and not self.dry:
            self.stop('bad_mode', f'gripper should be open before approach: {g:.3f}')
        if not (g < .03 or .68 < g < .82):
            self.stop('bad_mode', f'gripper not empty/open: {g:.3f}')
        qs, guard, tries = self.qs, None, 0
        k = PHASES.index(frm) if frm else 0
        while k <= last:
            ph = PHASES[k]
            ok, kind = True, None
            if ph == 'open':
                if self.state()['grips'][self.i] < .68:
                    ok, kind = self.grip(ph, .79)
            elif ph == 'hover':
                ok, kind = self.seg(ph, qs[0:1])
            elif ph == 'approach':
                ok, kind = self.seg(ph, qs[1:3])
            elif ph == 'close':
                ok, kind = self.grip(ph, CLOSE_STEPS[0])          # coarse: .79 -> .62, no contact yet
                if ok:
                    self.ramp(ph, CLOSE_STEPS[0], CLOSE_STEPS[-1])  # soft continuous close .62 -> .24
                    ok, kind = self.grip(ph, CLOSE_STEPS[-1])       # confirm target, read back, screenshot
            elif ph == 'grip_check':
                gv = self.state()['grips'][self.i]
                self.note('grip_check', grip=gv)
                print(f'grip_check {gv:.3f} (hold window {HOLD})', flush=True)
                if not HOLD[0] < gv < HOLD[1]:
                    ok, kind = False, 'grasp_miss'
                else:
                    guard = [max(.25, gv - .026), min(.45, gv + .03)]
            elif ph == 'lift':
                ok, kind = self.seg(ph, qs[3:4], guard)
            elif ph == 'carry':
                ok, kind = self.seg(ph, qs[4:13], guard)
            elif ph == 'seat':
                ok, kind = self.seg(ph, qs[13:15], guard)
            elif ph == 'unload':
                ok, kind = self.grip(ph, .40)
            elif ph == 'release':
                ok, kind = self.grip(ph, .79)
            elif ph == 'withdraw':
                ok, kind = self.seg(ph, qs[15:])
            elif ph == 'park':
                ok, kind = self.seg(ph, self.q0[self.i:self.i + 1])
            if ok:
                k += 1
                continue
            # deviation -> recovery inside this process
            tries += 1
            self.note('deviation', phase=ph, dev=kind, attempt=tries)
            print(f'deviation at {ph}: {kind} (attempt {tries}/{self.regrasp})', flush=True)
            if tries > self.regrasp:
                if ph in ('approach', 'close', 'grip_check'):
                    if ph != 'approach':
                        self.grip('safe_open', .79)
                    self.seg('back', qs[1::-1])
                self.finish(f'safe_stop after {kind} at {ph}')
                return
            if ph in ('close', 'grip_check', 'lift'):
                self.grip('reopen', .79)
                self.seg('back', qs[1:2])
                k = PHASES.index('approach')       # re-approach and re-grasp
            # other phases: retry the same phase
        self.finish('done' if last == len(PHASES) - 1 else f'stopped_after:{PHASES[last]}')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('snap')
    ap.add_argument('side', choices=['left', 'right'])
    ap.add_argument('--dry', action='store_true')
    ap.add_argument('--until', choices=PHASES)
    ap.add_argument('--from', dest='frm', choices=PHASES)
    a = ap.parse_args()
    Runner(a.snap, a.side, a.dry).go(a.until, a.frm)
