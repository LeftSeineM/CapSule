"""COLUMN_PLACE on robot 65 through the resident sdk65_lean service (one session, no re-launch).

  column65.py <snapshot_dir> left|right [--dry] [--until PHASE]

Sequence (12-16 post/transfer/unload order): open -> hover -> approach -> close -> grip_check ->
lift -> carry -> seat -> unload -> release -> withdraw -> park.
Paths come from <snapshot_dir>/base_plan.json (plan_bases65.py). Only whitelisted device stops end
the run (tower.device.classify); a missed grasp re-opens, backs out and re-approaches within the
params.yaml regrasp budget. Every request/receipt goes to .tmp/tower_v2/runs/<ts>/steps.jsonl.
"""
import argparse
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
SPEED = dict(hover=.30, approach=.20, lift=.14, carry=.30, seat=.18, withdraw=.24, park=.40, back=.20)
HOLD = (.255, .43)


def pose(q):
    return np.asarray(q, float).reshape(2, 6)


def pair(arm_rows, other, i):
    a = np.stack([arm_rows, np.tile(other, (len(arm_rows), 1))], axis=1)
    return a if i == 0 else a[:, ::-1]


class Runner:
    def __init__(self, snap, side, dry, plan_file='base_plan.json', max_step=None):
        self.max_step = max_step   # None: keep the old behaviour (stop when a joint step exceeds 1.95 rad)
        self.side, self.i, self.dry = side, int(side == 'right'), dry
        plan = json.loads((Path(snap) / plan_file).read_text(encoding='utf-8'))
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
        if ok:
            return True, None
        verdict, what = classify(str(r.get('error') or r.get('outcome')), 'state_error' not in r)
        if verdict == 'stop':
            self.stop(what, str(r.get('error')))
        return False, what

    def seg(self, phase, targets, guard=None):
        s = self.state()
        st = pose(s['q'])
        rows = np.vstack([st[self.i], np.atleast_2d(targets)])
        if self.max_step:   # subdivide big joint steps linearly (joint space; the extra points are NOT collision-screened)
            out = [rows[0]]
            for a, b in zip(rows[:-1], rows[1:]):
                n = int(np.ceil(float(np.max(np.abs(b - a))) / self.max_step))
                out += [a + (b - a) * k / n for k in range(1, max(n, 1) + 1)]
            rows = np.asarray(out)
        path = pair(rows, st[1 - self.i], self.i)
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
                ok, kind = self.grip(ph, .24)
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
    ap.add_argument('--plan', default='base_plan.json', help='plan file in the snapshot dir (default base_plan.json; mid columns: mid_plan.json)')
    ap.add_argument('--max-step', type=float, default=None, help='rad; subdivide larger joint steps (default: off)')
    ap.add_argument('--until', choices=PHASES)
    ap.add_argument('--from', dest='frm', choices=PHASES)
    a = ap.parse_args()
    Runner(a.snap, a.side, a.dry, a.plan, a.max_step).go(a.until, a.frm)
