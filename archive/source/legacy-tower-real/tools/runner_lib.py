"""Shared access to Runner and helpers from board65_shots.py (one place for the source-cut trick).

Why a cut: in board65_shots.py the CLI dispatch after `a = ap.parse_args()` (the `r = Runner(a.snap, ...)` block)
is NOT inside `if __name__ == '__main__':`, so `import board65_shots` raises NameError. Until that file is
fixed (indent the dispatch block under the guard), we load only the part before the CLI, in this one module.
The loader raises a clear error if the marker is missing, instead of silently loading the wrong thing.

Usage in a script (dry by default, --live to send):
    from runner_lib import make_runner, ns
    r = make_runner(scene_dir, cx_mm, live=False)
    pose, HOLD, OPEN, UNLOAD = ns('pose', 'HOLD', 'OPEN', 'UNLOAD')

make_runner sets TOWER_CX_MM, builds Runner(scene, dry) and applies align_servo.apply_offset.
This module never sends a motion command itself; only Runner methods called later do.
Status: new, not yet dry-run end to end against the one-off scripts. Verify with a dry run first.
"""
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE / 'board65_shots.py'
MARKER = 'ap = argparse.ArgumentParser'
_NS = None


def _load():
    global _NS
    if _NS is not None:
        return _NS
    src = SRC.read_text(encoding='utf-8')
    if MARKER not in src:
        raise RuntimeError(f'{SRC.name}: marker {MARKER!r} not found; update runner_lib._load')
    cut = src.index(MARKER)
    head = src[:cut].rstrip().splitlines()
    if head and head[-1].lstrip().startswith('if '):  # drop the `if __name__ == '__main__':` line
        cut = src.rfind('\n', 0, src.rfind('\n', 0, cut)) + 1
    d = {'__name__': 'bs', '__file__': str(SRC)}
    saved = sys.argv
    sys.argv = [SRC.name]
    try:
        exec(compile(src[:cut], str(SRC), 'exec'), d)
    finally:
        sys.argv = saved
    if 'Runner' not in d:
        raise RuntimeError('Runner not defined after loading board65_shots.py head')
    _NS = d
    return d


def ns(*names):
    """Fetch names (pose, tcp_pair, HOLD, OPEN, UNLOAD, PAIRED_SPEED, Runner, ...) from board65_shots."""
    d = _load()
    out = tuple(d[n] for n in names)
    return out[0] if len(out) == 1 else out


def make_runner(scene, cx_mm, live=False, offset=True):
    """Create a Runner for a scene dir. Dry unless live=True."""
    d = _load()
    if str(HERE) not in sys.path:
        sys.path.insert(0, str(HERE))
    os.environ['TOWER_CX_MM'] = str(cx_mm)
    saved = sys.argv
    sys.argv = [SRC.name, str(scene)] + ([] if live else ['--dry'])
    try:
        r = d['Runner'](str(scene), not live)
        if offset:
            from align_servo import apply_offset
            apply_offset(r)
    finally:
        sys.argv = saved
    return r
