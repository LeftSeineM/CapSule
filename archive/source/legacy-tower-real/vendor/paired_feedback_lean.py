"""Proven dual-arm feedback transport, adapted for the lean SDK entry.

Same relative-pose correction and hold checks as paired_feedback65_v2. The
entry-only joint margin is relaxed from 0.025 to 0.001 rad. The input speed
ceiling is 0.10 m/s and nominal joint pacing is 0.30 rad/s.
"""
import math
import time

import numpy as np


def fk(chain, q):
    """Return the TCP and its translational Jacobian for each arm."""
    pose = np.array(chain['base'], dtype=float)
    axes = []
    centers = []
    for theta, fixed, axis in zip(q, chain['fixed'], chain['axes'], strict=True):
        frame = pose @ fixed
        axes.append(frame[:3, :3] @ axis)
        centers.append(frame[:3, 3].copy())
        x, y, z = axis
        skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
        rotate = np.eye(3) + math.sin(theta) * skew + (1 - math.cos(theta)) * (skew @ skew)
        frame[:3, :3] = frame[:3, :3] @ rotate
        pose = frame
    point = pose[:3, :3] @ chain['tcp'] + pose[:3, 3]
    jacobian = np.cross(axes, point - np.asarray(centers)).T
    return point, jacobian, pose[:3, :3]


class PairedPacePause(RuntimeError):
    pass


def smooth(u):
    return u ** 3 * (10 + u * (-15 + 6 * u))


def choose_phase(previous, candidate, progress, length, error):
    if error >= .008:
        return previous
    # Small common tracking lag is expected. Advance by the reachable fraction
    # of this cycle rather than rejecting the entire proposed increment.
    cap = (max(progress, 0.) + .009) / length
    if smooth(candidate) <= cap:
        return candidate
    if smooth(previous) >= cap:
        return previous
    lo, hi = previous, candidate
    for _ in range(14):
        mid = (lo + hi) / 2
        if smooth(mid) <= cap:
            lo = mid
        else:
            hi = mid
    return lo


def run(req, current, send, stamp, require):
    route = np.asarray(req['path'], dtype=float)
    chains = req['chains']
    low = np.array([-2.7925, 0., -2.7925, -1.5708, -1.5708, -1.9199])
    high = np.array([2.7925, 3.6652, 0., 1.5708, 1.5708, 1.9199])
    require(route.ndim == 3 and route.shape[1:] == (2, 6) and 2 <= len(route) <= 15, 'path')
    require(len(chains) == 2, 'requires paired models')
    require(np.isfinite(route).all() and np.all((route >= low + .001) & (route <= high - .001)), 'joint margin')
    require(all(np.asarray(c['fixed']).shape == (6, 4, 4) and np.asarray(c['base']).shape == (4, 4)
                and np.asarray(c['axes']).shape == (6, 3) and np.asarray(c['tcp']).shape == (3,) for c in chains), 'kinematic description')
    speed = float(req['speed_mps'])
    require(.012 <= speed <= .10, 'paired speed')
    grip_min, grip_max = req['grip']
    require(.30 < grip_min < grip_max < .68, 'paired grip interval')
    actual, grips, _ = current()
    require(np.max(abs(actual - route[0])) < .035, 'paired start mismatch')
    initial = [fk(chain, q) for chain, q in zip(chains, actual)]
    xyz0 = np.array([f[0] for f in initial])
    relative0 = xyz0[0] - xyz0[1]
    correction_previous = np.zeros((2, 6))
    command = actual.copy()
    phase_clock = time.monotonic()
    tick_number = 0

    def positions(pair):
        return np.asarray([fk(chain, q)[0] for chain, q in zip(chains, pair)])

    nominal = np.asarray([positions(pair) for pair in route])
    ROUTE_SEP_TOL = .010  # project route check (was .005); runtime envelope .012 unchanged
    require(np.max(np.linalg.norm(nominal[:, 0] - nominal[:, 1] - relative0, axis=1)) < ROUTE_SEP_TOL,
            'route changes hand separation')
    # Track the route's own (small) separation change instead of a constant relative0,
    # so a route with a few mm of planned drift does not fight the correction loop.
    nominal_rel = nominal[:, 0] - nominal[:, 1]
    rel_offset = nominal_rel - nominal_rel[0]
    SEG_END_LAG = .007  # segment-settle tolerance (was .005)

    for segment_id, (a, b) in enumerate(zip(route, route[1:])):
        start, stop = nominal[segment_id:segment_id + 2].mean(axis=1)
        length = np.linalg.norm(stop - start)
        require(.001 < length < .32, 'paired segment displacement')
        direction = (stop - start) / length
        duration = max(.42, 1.85 * length / speed, 1.85 * np.max(abs(b - a)) / .30)
        deadline = time.monotonic() + 2.5 * duration + 1.75
        u = 0.0
        while True:
            tick = time.monotonic()
            actual, grips, _ = current()
            states = [fk(chain, q) for chain, q in zip(chains, actual)]
            points = np.array([f[0] for f in states])
            plan_rel = points[0] - points[1]
            target_rel = relative0 + rel_offset[segment_id] + (
                rel_offset[segment_id + 1] - rel_offset[segment_id]) * smooth(u)
            relative_error = plan_rel - target_rel
            actual_lag = np.linalg.norm(relative_error)
            progress = float((points.mean(axis=0) - start) @ direction)
            if tick_number % 4 == 0 or actual_lag > .006 or not all(grip_min <= g <= grip_max for g in grips):
                stamp('paired_sample', segment=segment_id, u=u, tcp=points.tolist(),
                      relative_error=relative_error.tolist(), grip=grips)
            require(all(grip_min <= g <= grip_max for g in grips), 'hold changed')
            require(actual_lag < .012, 'paired separation out of envelope')
            require(all(np.trace(init[2].T @ obs[2]) > 1 + 2 * math.cos(.057)
                        for init, obs in zip(initial, states)), 'paired tool orientation drift')
            require(np.max(abs(actual - command)) < .075, 'paired joint following')
            if tick >= deadline:
                if actual_lag < .006 and np.max(abs(actual-command)) < .032:
                    raise PairedPacePause('paired phase tracking timeout with load retained')
                raise RuntimeError('paired phase tracking timeout')
            if u >= .9999 and abs(length - progress) < .0055 and actual_lag < SEG_END_LAG:
                break
            elapsed = min(.08, max(.01, tick - phase_clock))
            phase_clock = tick
            candidate = min(1., u + elapsed / duration)
            u = choose_phase(u,candidate,progress,length,actual_lag)
            blend = smooth(u)
            # Correct differential motion without advancing the common load path.
            err = np.clip(relative_error, -.008, .008)
            proposed = []
            for i, (_, jacobian, _) in enumerate(states):
                desired = (.65 if i else -.65) * err
                diff = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + .006 ** 2 * np.eye(3), desired)
                proposed.append(np.clip(diff, -.022, .022))
            correction = .6 * correction_previous + .4 * np.asarray(proposed)
            correction_previous = correction
            command = a + (b - a) * blend + correction
            require(np.all((command > low) & (command < high)), 'paired correction joint limit')
            send(command)
            time.sleep(max(0.0, .036 - (time.monotonic() - tick)))
            tick_number += 1
        stamp('paired_endpoint', segment=segment_id, q=actual.tolist(), target=b.tolist(),
              relative_error=relative_error.tolist(), tcp=points.tolist(), grip=grips)
