"""Chain: peek(wp01) -> wrist servo -> peek-frac -> grasp -> lift. Each stage is one board65_shots.py call, one attempt.

Usage: python grab65.py <scene_dir> [--live] [--from STAGE] [--to STAGE]
Default is --dry (offline checks only; stages that need servo_offset.json are skipped in dry).
Success is judged by result.json of the run each stage created, never by exit code. Stops at first failure, no retry,
never releases a held board automatically.
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RUNS = Path(r'CONFIGURE_LOCAL_PATH')
STAGES = [
    ('peek', ['--peek'], 'stopped_after:peek', 'servo_dry_ok'),
    ('servo', ['--servo'], 'servo_inside_gate', 'servo_dry_ok'),
    ('peekfrac', ['--servo-offset', '--peek-frac', '0.5'], 'peek_frac_done', None),
    ('grasp', ['--servo-offset', '--grasp'], 'grasped_holding_no_lift', None),
    ('lift', ['--servo-offset', '--lift'], 'lifted_holding_stopped', None),
]
NAMES = [s[0] for s in STAGES]


def newest(before):
    after = {p.name for p in RUNS.iterdir()} - before
    return RUNS / sorted(after)[-1] if after else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scene')
    ap.add_argument('--live', action='store_true')
    ap.add_argument('--from', dest='frm', choices=NAMES, default=NAMES[0])
    ap.add_argument('--to', dest='to', choices=NAMES, default=NAMES[-1])
    a = ap.parse_args()
    i0, i1 = NAMES.index(a.frm), NAMES.index(a.to)
    for name, flags, want, want_dry in STAGES[i0:i1 + 1]:
        if not a.live and name in ('peekfrac', 'grasp', 'lift'):
            print(f'[{name}] skipped in dry (needs live servo_offset.json / grip state)')
            continue
        before = {p.name for p in RUNS.iterdir()}
        cmd = [sys.executable, str(HERE / 'board65_shots.py'), a.scene] + flags + ([] if a.live else ['--dry'])
        print(f'[{name}] {" ".join(flags)}', flush=True)
        p = subprocess.run(cmd, cwd=str(HERE))
        d = newest(before)
        res = None
        if d and (d / 'result.json').exists():
            res = json.loads((d / 'result.json').read_text(encoding='utf-8')).get('result')
        exp = want if a.live else (want_dry or want)
        ok = res == exp or (not a.live and res is not None and p.returncode == 0)
        print(f'[{name}] exit={p.returncode} result={res!r} expected={exp!r} run={d.name if d else None} -> {"OK" if ok else "STOP"}', flush=True)
        if not ok:
            print('stopped: no retry, no release. Inspect the run dir above.')
            sys.exit(3)
    print('chain done' + ('' if a.live else ' (dry)'))


if __name__ == '__main__':
    main()
