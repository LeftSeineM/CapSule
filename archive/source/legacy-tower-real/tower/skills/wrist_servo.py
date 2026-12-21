"""L1 wrist servo alignment + descent for the dual-arm board grasp.

Algorithm from vendor/reference/tower27.py (wrists / off_center / suggest / restore_gap /
descent_response / reassess_left / Trial.approach). Every exit condition there is replaced by
a deviation kind routed through tower.recovery.Recovery (see tower/AGENTS.md section 4):

  edge disagreement            -> take the conservative (smaller) correction, count measure_disagree
  insufficient jaw clearance   -> trim the correction to the room left, count gap_small
  gap direction unresolved     -> re-observe (unclear)
  repeated undertravel         -> lift the weak arm and re-measure (undertravel / lift_and_retry)
  no convergence / no change   -> step and repeat budgets, then fallback_order

Kinematics and the SDK are injected: observe() and move() are provided by the caller, so this
module is pure decision logic. Units: mm for offsets/heights, px for image gaps, rad for tilt.
Arm order is always [left, right].
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Optional, Sequence

from ..recovery import RESTART, RETRY, SAFE_STOP, SWITCH, Recovery

SIDES = ('left', 'right')

DEFAULTS = dict(
    gap_min_px=6.0, center_px=17.0, edge_off_mm=4.0,
    level_rad=0.024, tilt_step_rad=0.034,
    close_below_mm=18.0, work_height_mm=16.4,
    servo_gain=0.35, servo_bound_high_mm=2.0, servo_bound_low_mm=1.0, bound_switch_mm=27.0,
    descend_max_mm=3.0, recover_side_mm=1.5, recover_up_mm=1.5,
    edge_spread_mm=6.0, disagree_mm=3.0,
    weak_ratio=0.35, weak_min_ask_mm=2.5, weak_repeats=2, retreat_up_mm=5.0,
    max_steps=40,
)


def config(params: Optional[dict]) -> dict:
    cfg = dict(DEFAULTS)
    cfg.update((params or {}).get('servo', {}) or {})
    return cfg


def _clip(x: float, b: float) -> float:
    return max(-b, min(b, x))


# ---- measurement -----------------------------------------------------------------
@dataclass
class Reading:
    side: str
    px: float                 # signed pixel offset of the board centre (tower27 convention)
    dx_mm: float              # transverse correction estimate
    metric_mm: float
    projected_mm: float
    scale: float              # px per mm at the board top
    gap_px: float             # finger-to-edge gap
    angle_deg: float = 0.0
    edges_mm: Sequence[float] = ()
    disagree: bool = False


def measure(side: str, edges_mm: Sequence[float], projected_mm: Optional[float], scale: float,
            cue: Optional[dict], cfg: dict) -> tuple[Optional[Reading], Optional[str]]:
    """Fuse edge (metric) and projected estimates. -> (reading, None) or (None, 'unclear').
    Disagreement does not stop: the smaller-magnitude estimate is used and reading.disagree is set."""
    if cue is None or not edges_mm or projected_mm is None or not math.isfinite(projected_mm):
        return None, 'unclear'
    px = float(cue['center_px']) * (1 if side == 'right' else -1)
    metric = sum(edges_mm) / len(edges_mm)
    spread = max(edges_mm) - min(edges_mm)
    disagree = spread >= cfg['edge_spread_mm'] or abs(projected_mm - metric) >= cfg['disagree_mm']
    dx = min((metric, projected_mm), key=abs) if disagree else (metric + projected_mm) / 2
    return Reading(side, px, dx, metric, projected_mm, float(scale), float(cue['gap_px']),
                   float(cue.get('angle', 0.0)), tuple(edges_mm), disagree), None


def off_center(r: Reading, cfg: dict) -> bool:
    worst = max([abs(r.projected_mm)] + [abs(x) for x in r.edges_mm])
    return r.gap_px <= cfg['gap_min_px'] or worst > cfg['edge_off_mm'] or abs(r.px) > cfg['center_px']


# ---- planning --------------------------------------------------------------------
@dataclass
class Step:
    stage: str                        # close | servo | down | recover | reobserve | lift
    dx_mm: list = field(default_factory=lambda: [0.0, 0.0])
    dz_mm: list = field(default_factory=lambda: [0.0, 0.0])    # + up, - down
    tilt_rad: list = field(default_factory=lambda: [0.0, 0.0])
    kind: Optional[str] = None        # deviation to count before executing (None = normal step)
    note: str = ''


def plan(readings: Sequence[Reading], z_mm: Sequence[float], angles: Sequence[float], cfg: dict) -> Step:
    """One decision from fresh wrist readings, TCP heights above the table and pad tilts."""
    gmin = cfg['gap_min_px']
    gaps = [r.gap_px for r in readings]
    i = min(range(2), key=lambda k: gaps[k])
    if gaps[i] <= gmin:                                   # restore clearance before anything else
        v, other = readings[i], readings[1 - i]
        if other.gap_px <= gmin or abs(v.px) <= cfg['center_px']:
            return Step('reobserve', kind='unclear', note='gap direction unresolved')
        st = Step('recover', kind='gap_small', note=f'{SIDES[i]} gap {v.gap_px:.1f}px')
        st.dx_mm[i] = math.copysign(cfg['recover_side_mm'], v.px)
        st.dz_mm[i] = cfg['recover_up_mm']
        return st

    level = max(abs(a) for a in angles) > cfg['level_rad']
    off = [off_center(r, cfg) for r in readings]
    if not level and not any(off) and max(z_mm) < cfg['close_below_mm']:
        return Step('close')

    st = Step('servo' if (level or any(off)) else 'down')
    for k, r in enumerate(readings):
        if level:
            st.tilt_rad[k] = _clip(angles[k], cfg['tilt_step_rad'])
        if off[k]:
            bound = cfg['servo_bound_high_mm'] if z_mm[k] > cfg['bound_switch_mm'] else cfg['servo_bound_low_mm']
            dx = _clip(cfg['servo_gain'] * r.dx_mm, bound)
            room = (r.gap_px - gmin) / abs(r.scale) if r.scale else 0.0
            if abs(dx) > room:                            # keep projected jaw clearance
                dx = math.copysign(max(room, 0.0), dx)
                st.kind, st.note = 'gap_small', f'{SIDES[k]} correction trimmed to {dx:.2f}mm'
            st.dx_mm[k] = dx
        if st.stage == 'down':
            st.dz_mm[k] = -min(cfg['descend_max_mm'], max(0.0, z_mm[k] - cfg['work_height_mm']))
    return st


class UndertravelTracker:
    """Consecutive weak descents per arm (tower27 descent_response). asked/actual: + = downward mm."""

    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.count = [0, 0]

    def update(self, asked: Sequence[float], actual: Sequence[float]) -> list:
        c, weak = self.cfg, []
        for i in range(2):
            if asked[i] > 0.5:
                if asked[i] >= c['weak_min_ask_mm'] and 0 < actual[i] < c['weak_ratio'] * asked[i]:
                    self.count[i] += 1
                else:
                    self.count[i] = 0
            if self.count[i] >= c['weak_repeats']:
                weak.append(i)
        return weak

    def reset(self, i: int) -> None:
        self.count[i] = 0


# ---- skill loop ------------------------------------------------------------------
@dataclass
class Obs:
    readings: Optional[list]          # [left, right] Readings, or None
    kind: Optional[str] = None        # deviation from perception (e.g. 'unclear')
    z_mm: Sequence[float] = (0.0, 0.0)
    angles: Sequence[float] = (0.0, 0.0)


@dataclass
class MoveResult:
    ok: bool
    kind: Optional[str] = None
    asked_mm: Sequence[float] = (0.0, 0.0)    # requested downward travel per arm
    actual_mm: Sequence[float] = (0.0, 0.0)   # observed downward travel per arm


@dataclass
class ServoResult:
    status: str                       # ready | switch | restart | safe_stop
    strategy: str
    steps: int
    restarts: int
    note: str = ''


def run(observe: Callable[[], Obs], move: Callable[[Step], MoveResult], rec: Recovery, cfg: dict) -> ServoResult:
    """Align both wrists and descend until the pads are ready to close. Never raises on deviation;
    DeviceStop from observe/move propagates (whitelisted stop)."""
    tracker = UndertravelTracker(cfg)
    recent: deque = deque(maxlen=4)
    steps = 0

    def route(d) -> Optional[ServoResult]:
        if d.action == RETRY:
            return None
        status = {SWITCH: 'switch', RESTART: 'restart', SAFE_STOP: 'safe_stop'}[d.action]
        return ServoResult(status, d.strategy, steps, d.restarts, d.kind)

    while True:
        if steps >= cfg['max_steps']:                     # step budget spent -> next strategy
            d = rec.on_deviation('asymmetric', note='max_steps')
            while d.action == RETRY:
                d = rec.on_deviation('asymmetric', note='max_steps')
            return route(d)

        obs = observe()
        if obs.kind or not obs.readings:
            res = route(rec.on_deviation(obs.kind or 'unclear'))
            if res:
                return res
            continue
        if any(r.disagree for r in obs.readings):          # conservative value already chosen
            res = route(rec.on_deviation('measure_disagree'))
            if res:
                return res

        step = plan(obs.readings, obs.z_mm, obs.angles, cfg)
        if step.stage == 'close':
            rec.on_success(stage='close', steps=steps)
            return ServoResult('ready', rec.strategy, steps, rec.restarts)
        if step.stage == 'reobserve':
            res = route(rec.on_deviation(step.kind or 'unclear', note=step.note))
            if res:
                return res
            continue
        if step.kind:
            res = route(rec.on_deviation(step.kind, note=step.note))
            if res:
                return res

        sig = (step.stage, tuple(round(x, 1) for x in [*step.dx_mm, *step.dz_mm, *step.tilt_rad]),
               tuple(round(z, 1) for z in obs.z_mm))
        if sig in recent:                                 # same correction from same pose: need new evidence
            res = route(rec.on_deviation('unclear', note='unchanged correction'))
            if res:
                return res
            continue
        recent.append(sig)

        mv = move(step)
        steps += 1
        if not mv.ok:
            res = route(rec.on_deviation(mv.kind or 'unclear'))
            if res:
                return res
            continue

        if step.stage == 'down':
            weak = tracker.update(mv.asked_mm, mv.actual_mm)
            if weak:
                res = route(rec.on_deviation('undertravel', arms=weak,
                                             asked_mm=list(mv.asked_mm), actual_mm=list(mv.actual_mm)))
                if res:
                    return res
                up = [cfg['retreat_up_mm'] if i in weak else 0.0 for i in range(2)]
                lm = move(Step('lift', dz_mm=up, note='undertravel retreat'))
                steps += 1
                for i in weak:
                    tracker.reset(i)
                if not lm.ok:
                    res = route(rec.on_deviation(lm.kind or 'unclear'))
                    if res:
                        return res
                continue

        if not step.kind and not any(tracker.count):
            rec.on_success(stage=step.stage)
