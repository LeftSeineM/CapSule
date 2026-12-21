"""Local Align skill. Poses use metres, horizontal axes and a common reference frame.
No task names, device connection, model calls or command submission.
"""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math

import numpy as np


def unit(axis):
    direction = np.asarray(axis, float)
    if direction.shape != (2,) or not np.isfinite(direction).all() or np.linalg.norm(direction) < 1e-8:
        raise ValueError("invalid horizontal axis")
    return direction / np.linalg.norm(direction)


def residual(goal, surface):
    actual, target = unit(surface["axis"]), unit(goal["axis"])
    angle = math.atan2(actual[0]*target[1] - actual[1]*target[0], actual @ target)
    turn = (angle + math.pi/2) % math.pi - math.pi/2
    delta = np.subtract(goal["center"][:2], surface["center"][:2])
    if delta.shape != (2,) or not np.isfinite(delta).all():
        raise ValueError("invalid center")
    return delta, turn


@dataclass(frozen=True)
class Align:
    tolerance_mm: float
    tolerance_deg: float
    step_mm: float = 12.
    step_deg: float = 3.
    axes: tuple = ("x", "y", "yaw")

    def __post_init__(self):
        limits = (self.tolerance_mm, self.tolerance_deg, self.step_mm, self.step_deg)
        if not np.isfinite(limits).all() or min(limits) <= 0:
            raise ValueError("invalid tolerance or step")
        if not self.axes or set(self.axes) - {"x", "y", "z", "yaw"}:
            raise ValueError("invalid axes")

    def evaluate(self, source, target):
        """Only measure requested axes. An unobservable axis must never read as zero."""
        if not source or not target:
            return dict(action="observe", reason="missing_pose")
        try:
            if "yaw" in self.axes:
                _, turn = residual(target, source)
            else:
                turn = 0.
            delta = np.zeros(3)
            for i, axis in enumerate(("x","y","z")):
                if axis in self.axes:
                    delta[i] = float(target["center"][i]) - float(source["center"][i])
            if not np.isfinite(delta).all():
                raise ValueError
        except (ValueError, KeyError, IndexError, TypeError):
            return dict(action="observe", reason="incomplete_geometry")
        distance = float(np.linalg.norm(delta)*1000)
        degrees = math.degrees(turn)
        error = max(distance/self.tolerance_mm, abs(degrees)/self.tolerance_deg)
        action = "aligned" if error <= 1 else "align"
        if distance > 50 or abs(degrees) > 12:
            action = "replan"
        return dict(action=action, delta_mm=(delta*1000).tolist(), yaw_deg=degrees, error=error)

    def candidate(self, q, source, target, sides, fk, solve):
        """Rotate around the measured object centre, preserving the in-hand offset."""
        report = self.evaluate(source, target)
        if report["action"] in ("replan","observe"):
            raise ValueError(report.get("reason", "outside local alignment range"))
        q = np.asarray(q, float).reshape(2, 6)
        if tuple(sides) not in ((0,), (1,), (0,1)) or not np.isfinite(q).all():
            raise ValueError("invalid arm or joints")
        delta = np.array(report["delta_mm"])
        shift = delta * min(.8, self.step_mm / max(1e-9, np.linalg.norm(delta))) / 1000
        degrees = float(np.clip(report["yaw_deg"]*.75, -self.step_deg, self.step_deg))
        yaw = math.radians(degrees)
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
        pivot = np.asarray(source["center"],float)
        if pivot.shape != (3,) or not np.isfinite(pivot).all():
            raise ValueError("invalid pivot")
        end = q.copy()
        start_points, end_points = [], []
        for side in sides:
            point, orient = fk(side, q[side])
            goal = pivot + shift + rotation @ (point-pivot)
            end[side] = solve(side, goal, rotation @ orient, q[side])
            start_points.append(point)
            end_points.append(fk(side, end[side])[0])
        if not np.isfinite(end).all():
            raise ValueError("invalid inverse kinematics")
        if len(sides) == 2:
            drift = (end_points[0]-end_points[1]) - (start_points[0]-start_points[1])
            if np.linalg.norm(drift) >= .005:
                raise ValueError("paired rotation requires a new transport plan")
        return dict(start=q.tolist(), end=end.tolist(), shift_mm=(shift[:2]*1000).tolist(),
                    dz_mm=shift[2]*1000, yaw_deg=degrees, needs_path_check=True)


class AlignWorker:
    """One current observation at a time. Cancel queued obsolete frames, discard late results."""
    def __init__(self):
        self.pool = ThreadPoolExecutor(max_workers=2, thread_name_prefix="align")
        self.current = None

    def submit(self, binding, stamp, jobs):
        self.invalidate()
        ticket = (dict(binding), stamp, {name:self.pool.submit(fn, *args)
                                        for name, (fn, args) in jobs.items()})
        self.current = ticket
        return ticket

    def collect(self, ticket, binding):
        if ticket is not self.current or ticket[0] != binding:
            return None
        result = {name:future.result() for name, future in ticket[2].items()}
        if ticket is not self.current or ticket[0] != binding:
            return None
        self.current = None
        return result

    def invalidate(self):
        if self.current:
            for future in self.current[2].values():
                future.cancel()
        self.current = None

    def close(self):
        self.invalidate()
        self.pool.shutdown(wait=True, cancel_futures=True)
