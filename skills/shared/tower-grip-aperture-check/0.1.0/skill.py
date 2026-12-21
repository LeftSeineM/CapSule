import numpy as np

class Hold(RuntimeError):
    """The active intent must be discarded and the scene observed again."""

def grip_check(g, kind, arms, close_reference=None):
    bounds = {'long': (0.4, 0.66), 'short': (0.4, 0.66), 'post': (0.24, 0.46), 'cap': (0.31, 0.49), 'roof': (0.28, 0.46)}
    low, high = bounds[kind]
    arms = list(arms)
    board = kind in ('long', 'short')
    if board and sorted(arms) != [0, 1] or (not board and len(arms) != 1):
        raise Hold('wrong number of holding arms')
    actual = np.asarray(g, dtype=float)[arms]
    if not np.isfinite(actual).all() or np.any(actual < low) or np.any(actual > high):
        raise Hold('unexpected grip width')
    if board and np.ptp(actual) > 0.085:
        raise Hold('board aperture disagreement')
    if close_reference is not None:
        initial = np.asarray(close_reference, dtype=float)[arms]
        if not np.isfinite(initial).all() or np.max(np.abs(initial - actual)) > 0.045:
            raise Hold('grip drift since closure')

call = grip_check
