"""Pure planning and observation replay. No command transport or SDK."""

from collections import deque
from copy import deepcopy
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import dataclass, field
from threading import Lock
from time import perf_counter
import numpy as np

from robot import LIMIT, fk
from board_access import lift_clearance, outline
import cv2


@dataclass(frozen=True)
class Skill:
    part: str
    supports: tuple
    mode: str
    orientation: str
    relation: str = "stable_on"

    @property
    def paired(self):
        return self.mode == "paired"


def task(bottom=("left_base", "right_base"), upper=("right_middle", "left_middle")):
    if sorted(bottom) != ["left_base", "right_base"] or sorted(upper) != [
        "left_middle",
        "right_middle",
    ]:
        raise ValueError("需要两对独立支柱")
    return [
        *(Skill(part, ("table",), "single", "cross") for part in bottom),
        Skill("base_board", tuple(bottom), "paired", "bridge"),
        *(Skill(part, ("base_board",), "single", "cross") for part in upper),
        Skill("upper_board", tuple(upper), "paired", "bridge"),
        Skill("cap", ("upper_board",), "single", "parallel"),
        Skill("roof", ("cap",), "single", "ridge_cross"),
    ]


def normalize(direction):
    a = np.array(direction[:2], float)
    if not np.isfinite(a).all() or np.linalg.norm(a) < 1e-6:
        raise ValueError("缺少方向")
    a /= np.linalg.norm(a)
    return a if a[1] >= 0 else -a


def relative_goal(skill, observed, span=None, first=None):
    """All dimensions in metres. Only measured or explicitly proposed supports."""
    bases = [observed[key] for key in skill.supports]
    center = np.mean([p["center"][:2] for p in bases], axis=0)
    level = [p["support_z"] + p["dims"][2] for p in bases]
    if skill.paired:
        delta = np.subtract(bases[0]["center"][:2], bases[1]["center"][:2])
        axis = normalize(delta)
        if np.ptp(level) > 0.005:
            raise ValueError("两支撑高度不一致")
    else:
        axis = normalize(bases[0]["axis"])
    if skill.orientation == "cross":
        bridge = "base_board" if "base" in skill.part else "upper_board"
        if span is None or not 0 < span < observed[bridge]["dims"][0]:
            raise ValueError("柱距不可用")
        sign = 1 if skill.part.startswith("left") else -1
        if first is not None:
            center = observed[first]["center"][:2] + sign * span * axis
        else:
            center += sign * 0.5 * span * axis
    if skill.orientation in ("cross", "ridge_cross"):
        axis = np.array([axis[1], -axis[0]])
    return dict(
        center=[*center, float(np.mean(level))],
        axis=axis.tolist(),
        support_z=max(level),
    )


def tool_target(base_support, support_object, tool_object):
    for T in (base_support, support_object, tool_object):
        if (
            T.shape != (4, 4)
            or not np.isfinite(T).all()
            or not np.allclose(T[3], [0, 0, 0, 1])
            or not np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-6)
            or np.linalg.det(T[:3, :3]) < 0
        ):
            raise ValueError("位姿无效")
    return base_support @ support_object @ np.linalg.inv(tool_object)


def access_plan(future, proposed):
    blockers = {}
    for key, part in future.items():
        if part["support_z"] >= proposed["support_z"] + proposed["dims"][2]:
            continue
        report = lift_clearance(part, proposed)
        if report["投影重叠平方毫米"]:
            blockers[key] = report
    return blockers


def plan_window(queue, observations, planner, remaining=3):
    """Precompute only the dependencies already observed. Never forecast successful contact."""
    for skill in list(queue)[:remaining]:
        key = skill.part
        if key not in observations:
            continue
        planner.prepare((key, "source"), (key,), outline, observations[key])
        if skill.relation == "stage" or not all(
            name in observations and observations[name].get("placed")
            for name in skill.supports
        ):
            continue
        required = {name: observations[name] for name in skill.supports}
        span = None
        first = None
        if skill.orientation == "cross":
            bridge = "base_board" if "base" in key else "upper_board"
            if bridge not in observations or "post_span" not in observations[bridge]:
                continue
            required[bridge] = observations[bridge]
            span = observations[bridge]["post_span"]
            other = (
                key.replace("left", "right")
                if key.startswith("left")
                else key.replace("right", "left")
            )
            if observations.get(other, {}).get("placed"):
                required[other] = observations[other]
                first = other
        planner.prepare(
            (key, "goal"), tuple(required), relative_goal, skill, required, span, first
        )


def correction(review):
    """Normalized advisory residual for a new observation, never a robot displacement."""
    decision = seat_evidence(review)
    if decision != "recenter":
        return dict(decision=decision)
    wrist, head = review["wrist"], review["direct"]
    if wrist * head <= 0:
        return dict(decision="observe")
    offset = (wrist + head) / 2
    return dict(
        decision=decision,
        normalized_error=offset / review["board_size"][1],
        direction="near" if offset > 0 else "far",
        requires_new_frame=True,
    )


def temporary_site(part, scene, clear_points, margin=0.025):
    """Only consider caller-supplied observed free patches. IK still required."""
    options = []
    for xy in clear_points:
        shape = dict(
            part, center=xy, dims=np.array(part["dims"]) + [2 * margin, 2 * margin, 0]
        )
        if all(
            cv2.intersectConvexConvex(outline(shape), outline(p))[0] <= 0 for p in scene
        ):
            options.append(xy)
    return min(
        options,
        key=lambda xy: np.linalg.norm(np.subtract(xy, part["center"][:2])),
        default=None,
    )


def board_candidates(part, goal, fractions):
    axis = normalize(part["axis"])
    target = normalize(goal["axis"])
    length, width, thickness = part["dims"]
    for fraction in fractions:
        spread = length * fraction
        if spread <= width or length - spread < width:
            continue
        offsets = np.array([[spread / 2], [-spread / 2]])
        yield dict(
            separation_mm=spread * 1000,
            thickness=thickness,
            source=(part["center"][:2] + offsets * axis).tolist(),
            destination=(goal["center"][:2] + offsets * target).tolist(),
            source_closing=[axis[1], -axis[0]],
            target_closing=[target[1], -target[0]],
        )


def path_diagnostics(waypoints):
    """Reject bad shapes and joint limits. FK and IK consistency is not collision clearance."""
    q = np.asarray(waypoints, float)
    if q.ndim != 3 or q.shape[1:] != (2, 6) or not np.isfinite(q).all() or not len(q):
        raise ValueError("关节序列无效")
    tcp = np.array([[fk(i, arm)[0] for i, arm in enumerate(pair)] for pair in q])
    return dict(
        samples=len(q),
        limits_ok=bool(((q >= LIMIT[0]) & (q <= LIMIT[1])).all()),
        min_tcp_gap_mm=float(
            np.min(np.linalg.norm(tcp[:, 0] - tcp[:, 1], axis=1)) * 1000
        ),
        swept_clearance=None,
    )


CATEGORIES = (
    "agent",
    "agent_blocking",
    "capture",
    "cv",
    "ik",
    "collision",
    "plan",
    "sdk",
    "motion",
    "handoff",
    "recovery",
    "prefetch",
    "queue_wait",
    "recording",
)


class Timing:
    def __init__(self):
        self.events = []
        self.lock = Lock()

    def add(self, category, start, finish):
        if (
            category not in CATEGORIES
            or not np.isfinite([start, finish]).all()
            or finish < start
        ):
            raise ValueError("事件或时间无效")
        with self.lock:
            self.events.append((category, start, finish))

    @contextmanager
    def measure(self, category):
        start = perf_counter()
        try:
            yield
        finally:
            self.add(category, start, perf_counter())

    def report(self):
        with self.lock:
            events = list(self.events)
        bounds = sorted({v for _, a, b in events for v in (a, b)})
        spans = {k: 0.0 if any(e[0] == k for e in events) else None for k in CATEGORIES}
        overlap = 0.0
        for a, b in zip(bounds, bounds[1:]):
            active = {k for k, l, r in events if l <= a and b <= r}
            for k in active:
                spans[k] += b - a
            if "motion" in active and active.intersection(
                ("prefetch", "plan", "ik", "collision")
            ):
                overlap += b - a
        spans["plan_motion_overlap"] = (
            overlap
            if spans["motion"] is not None
            and any(
                spans[k] is not None for k in ("prefetch", "plan", "ik", "collision")
            )
            else None
        )
        return spans


class Lookahead:
    """One scheduling thread, immutable input snapshots, pure background calculations."""

    def __init__(self, timing):
        self.pool = ThreadPoolExecutor(max_workers=2)
        self.versions = {}
        self.pending = {}
        self.timing = timing

    def invalidate(self, *keys):
        for k in keys:
            self.versions[k] = self.versions.get(k, 0) + 1
        for task_id, (stamp, future) in list(self.pending.items()):
            if set(keys).intersection(stamp):
                future.cancel()
                del self.pending[task_id]

    def prepare(self, key, dependencies, fn, *args):
        stamp = {
            k: self.versions.get(k, 0) for k in (*dependencies, "calibration", "plan")
        }
        if key in self.pending and self.pending[key][0] == stamp:
            return self.pending[key][1]
        snapshot = deepcopy(args)

        def compute():
            with self.timing.measure("prefetch"):
                return fn(*snapshot)

        future = self.pool.submit(compute)
        self.pending[key] = (stamp, future)
        return future

    def take(self, key):
        if key not in self.pending:
            raise ValueError("已失效，重算")
        stamp, future = self.pending[key]
        with self.timing.measure("queue_wait"):
            result = future.result()
        if any(self.versions.get(k, 0) != v for k, v in stamp.items()):
            raise ValueError("场景已变")
        return result

    def close(self):
        self.pool.shutdown(wait=True, cancel_futures=True)


def seat_evidence(record):
    """Return a local recovery request. Contact and release clearance need separate evidence."""
    if (
        not isinstance(record, dict)
        or record.get("yaw") is None
        or not np.isfinite(record["yaw"])
    ):
        return "observe"
    if abs(record["yaw"]) > 12:
        return "rotate"
    fields = ("grip_shift", "end", "direct", "wrist")
    if any(record.get(k) is None or not np.isfinite(record[k]) for k in fields):
        return "observe"
    if (
        len(record.get("board_size", ())) != 2
        or not np.isfinite(record["board_size"]).all()
        or min(record["board_size"]) <= 0
    ):
        return "observe"
    if record["grip_shift"] > 5 or record["end"] <= 0:
        return "observe"
    if abs(record["direct"] - record["wrist"]) > 10:
        return "observe"
    if max(abs(record["direct"]), abs(record["wrist"])) > record["board_size"][1] / 4:
        return "recenter"
    return "check_support"


def support_geometry(part, supports, uncertainty_mm):
    """A necessary planar test. A gap between the two contacts is expected for a bridge."""
    footprint = outline(part)
    contacts = []
    if not supports or not np.isfinite(uncertainty_mm) or uncertainty_mm < 0:
        return False
    for base in supports:
        area, shape = cv2.intersectConvexConvex(footprint, outline(base))
        if area <= 0 or shape is None:
            return False
        contacts.append(shape)
    hull = cv2.convexHull(np.vstack(contacts))
    center = tuple(np.array(part["center"][:2]) * 1000)
    return cv2.pointPolygonTest(hull, center, True) > uncertainty_mm


def chain_check(segments, scene_version):
    """Fail closed on incomplete path validation including open-finger swept volumes."""
    for name in (
        "approach",
        "close",
        "lift",
        "transfer",
        "seat",
        "release",
        "withdraw",
    ):
        proof = segments.get(name, {})
        if proof.get("scene_version") != scene_version:
            return name, "refresh"
        if any(
            proof.get(k) is not True for k in ("ik", "limits", "swept", "pair_clear")
        ):
            return name, "replan"
    return "complete", "checked"


PHASES = (
    "locate",
    "approach",
    "align",
    "close",
    "lift",
    "transfer",
    "seat",
    "release",
    "withdraw",
    "verify",
)
REQUIRED = {
    "locate": ("visible", "route_to_exit", "future_access"),
    "approach": ("arrival",),
    "align": ("parallel", "centered"),
    "close": ("hold",),
    "lift": ("follows", "hold", "in_hand"),
    "transfer": ("hold", "arrival"),
    "seat": ("alignment", "support", "release_clear", "exit_clear", "hold"),
    "release": ("opened", "stable"),
    "withdraw": ("clear",),
    "verify": ("stable", "relation", "orientation"),
}
RECOVERY = {
    "visible": "observe",
    "parallel": "align",
    "centered": "align",
    "hold": "check_hold",
    "in_hand": "observe",
    "follows": "check_hold",
    "future_access": "stage_blocker",
    "route_to_exit": "replan",
    "support": "observe",
    "alignment": "align",
    "stable": "observe",
}
COMMON = ("device", "fresh", "collision_checked", "path_checked", "recording")


@dataclass
class Execution:
    """Consume evidence events only. No methods issue robot commands."""

    queue: deque = field(default_factory=lambda: deque(task()))
    phase: str = "locate"
    generation: int = 0
    accepted: set = field(default_factory=set)
    paused: bool = False
    failed: set = field(default_factory=set)
    last_stamp: float = -1
    prepared: set = field(default_factory=set)
    scene_version: int = 0

    def changed(self, keys, planner):
        planner.invalidate(*keys)
        self.generation += 1
        self.scene_version += 1
        if self.phase == "release":
            self.phase = "seat"

    def insert_preparation(self, part):
        if (
            self.phase != "locate"
            or not self.queue
            or part not in [p.part for p in list(self.queue)[1:]]
        ):
            raise ValueError("无可暂存的后续物件")
        if part in self.prepared or any(
            s.relation == "stage" and s.part == part for s in self.queue
        ):
            raise ValueError("同一遮挡持续存在，需调整布局")
        self.queue.appendleft(
            Skill(
                part,
                ("buffer",),
                "paired" if part.endswith("board") else "single",
                "keep",
                "stage",
            )
        )
        self.generation += 1

    def advise(self, decision, version, order=(), planner=None):
        if version != self.generation:
            return "stale"
        if decision == "INTERRUPT":
            self.paused = True
        elif decision == "UPDATE":
            items = list(self.queue)
            if (
                not items
                or any(x.relation == "stage" for x in items)
                or len(set(order)) != len(items) - 1
                or len(order) != len(items) - 1
            ):
                raise ValueError("仅可重排未来工序")
            remaining = {x.part: x for x in items[1:]}
            if set(order) != set(remaining):
                raise ValueError("物体清单不一致")
            done = self.accepted | {"table", items[0].part}
            for k in order:
                if not set(remaining[k].supports) <= done:
                    raise ValueError("支撑顺序不成立")
                done.add(k)
            self.queue = deque([items[0]] + [remaining[k] for k in order])
        elif decision == "CONTINUE":
            return "continue"
        else:
            raise ValueError("未知决策")
        if planner is not None:
            planner.invalidate("plan")
        self.generation += 1
        return decision

    def observe(self, part, phase, version, stamp, facts, *, before_first_motion=False):
        if self.paused or not self.queue:
            return "hold"
        skill = self.queue[0]
        if (
            (part, phase, version) != (skill.part, self.phase, self.generation)
            or not np.isfinite(stamp)
            or stamp <= self.last_stamp
        ):
            return "stale"
        self.last_stamp = stamp
        if not set(skill.supports) <= self.accepted | {"table", "buffer"}:
            return "missing_support"
        # A read-only opening snapshot can precede the first recorded command.
        required = COMMON
        if before_first_motion and phase == "locate":
            required = tuple(k for k in COMMON if k != "recording")
        if not all(facts.get(k) is True for k in required):
            self.paused = True
            return "hold"
        keys = REQUIRED[phase]
        if phase == "locate" and skill.relation == "stage":
            keys += ("buffer_clear",)
        if (
            phase == "locate"
            and not self.accepted
            and facts.get("inventory_complete") is not True
        ):
            return "observe"
        if phase == "seat" and facts.get("hold") is not True:
            self.paused = True
            return "hold"
        if phase == "seat" and facts.get("scene_version") != self.scene_version:
            return "observe"
        if (
            phase == "seat"
            and skill.part.endswith("_middle")
            and "seat_review" not in facts
        ):
            return "observe"
        if phase == "seat" and "seat_review" in facts:
            feedback = seat_evidence(facts["seat_review"])
            if feedback != "check_support":
                self.generation += 1
                key = (part, phase, feedback)
                if key in self.failed:
                    self.paused = True
                    return "interrupt"
                self.failed.add(key)
                return feedback
        if skill.paired and phase in ("close", "lift", "transfer", "seat"):
            keys += ("both_held", "synchronized")
        if skill.paired and phase == "seat":
            keys += ("both_supported",)
        missing = next((k for k in keys if facts.get(k) is not True), None)
        self.generation += 1
        if missing:
            key = (part, phase, missing)
            if missing in ("hold", "both_held", "synchronized", "follows", "opened"):
                self.paused = True
                return "hold"
            if key in self.failed:
                self.paused = True
                return "interrupt"
            self.failed.add(key)
            return RECOVERY.get(missing, "replan")
        if phase == "verify":
            self.queue.popleft()
            if skill.relation == "stage":
                self.prepared.add(part)
            else:
                self.accepted.add(part)
            self.phase = "locate" if self.queue else "final_review"
        else:
            self.phase = PHASES[PHASES.index(phase) + 1]
        return self.phase

    def complete(self, checks):
        return (
            not self.paused
            and not self.queue
            and self.phase == "final_review"
            and self.accepted == {x.part for x in task()}
            and all(
                checks.get(k) is True
                for k in (
                    "all_visible_or_tracked",
                    "all_supports",
                    "boards_stable",
                    "roof_axis",
                    "withdrawn",
                    "stable_after_withdrawal",
                )
            )
        )
