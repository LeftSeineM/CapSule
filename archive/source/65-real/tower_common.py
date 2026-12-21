"""Replay-only EX001 task entry. No SDK connection or command methods."""

from collections import Counter
from dataclasses import dataclass, asdict
import numpy as np
from evidence import validate_packet
from vision import scan
from tower_cycle import startup, resume
from tower_offline import relative_goal
from robot import DIMS
from sdk_observation import SERIAL

EXPECTED = Counter(post=4, long=1, short=1, cap=1, roof=1)


@dataclass(frozen=True)
class Scene:
    source: str
    identity: str
    table_m: float
    items: tuple
    q: tuple
    grips: tuple
    stamp_s: float


def scene(source, identity, z, objects, q, g, t):
    z = float(z)
    if (
        not np.isfinite([z, t]).all()
        or np.shape(q) not in [(2, 6), (12,)]
        or np.shape(g) != (2,)
    ):
        raise ValueError("bad state")
    raw = np.r_[np.ravel(q), g]
    if not np.isfinite(raw).all():
        raise ValueError("feedback")
    items = []
    for obj in objects:
        kind = obj["kind"]
        xy = np.asarray(obj.get("center", obj.get("xy")), float)
        axis = np.asarray(obj["axis"], float)
        if (
            kind not in DIMS
            or xy.shape != (2,)
            or axis.shape != (2,)
            or not np.isfinite([xy, axis]).all()
            or np.linalg.norm(axis) < 1e-6
        ):
            raise ValueError("invalid object")
        items.append(
            dict(
                kind=kind,
                center=xy.tolist(),
                axis=(axis / np.linalg.norm(axis)).tolist(),
                dims=list(DIMS[kind]),
                support_z=z,
            )
        )
    return Scene(
        source, identity, z, tuple(items), tuple(raw[:12]), tuple(raw[12:]), float(t)
    )


def isaac(packet, previous=None):
    validate_packet(packet, previous)
    z, objects = scan(packet)
    return scene(
        "isaac", "sim", z, objects, packet["q"], packet["grip"], packet["stamp"]
    )


def sdk65(owner, packet, frames):
    if (
        owner.get("serial") != SERIAL
        or not owner.get("ok")
        or not packet.get("ok")
        or packet.get("recording", {}).get("healthy") is not True
    ):
        raise ValueError("SDK owner or recording")
    meta = startup(owner, packet, frames)
    ts = np.array(list(meta["captures"].values()), float)
    if len(ts) != 4 or not np.isfinite(ts).all() or np.ptp(ts) > 0.15:
        raise ValueError("skew")
    s = meta["state"]
    return scene(
        "sdk65",
        meta["session"],
        meta["table_m"],
        meta["candidates"],
        s["q"],
        s["grips"],
        ts.min(),
    )


def review(
    view,
    relations=None,
    bottom=("left_base", "right_base"),
    upper=("right_middle", "left_middle"),
):
    # Only independently confirmed support relations can advance the common queue.
    relations = {} if relations is None else relations
    state = resume(relations, dict(bottom=bottom, upper=upper))
    kinds = Counter(o["kind"] for o in view.items)
    result = dict(
        source=view.source,
        table_m=view.table_m,
        counts=dict(kinds),
        verified_parts=sorted(state.accepted),
        phase=state.phase,
        queue=[asdict(v) for v in state.queue],
        motion=False,
    )
    if state.queue and kinds != EXPECTED and not state.accepted:
        return dict(
            result, phase="observe", reason="inventory incomplete", next_part=None
        )
    if not state.queue:
        return dict(result, next_part=None)
    skill = state.queue[0]
    result.update(next_part=skill.part)
    if skill.paired:
        for k in skill.supports:
            v = relations[k]
            if not np.isfinite(np.r_[v["center"], v["dims"], v["support_z"]]).all():
                raise ValueError("support")
        result["bridge"] = relative_goal(skill, relations)
    return result


class ReviewSession:
    """Consume measured facts with the same Execution gates on either backend. No command transport."""

    def __init__(self, view, relations=None, **order):
        self.source = (view.source, view.identity)
        self.state = resume(relations or {}, order or None)
        self.initial_stamp = view.stamp_s

    def observe(self, view, part, phase, version, facts):
        if self.source != (view.source, view.identity):
            raise ValueError("session mismatch")
        if view.stamp_s < self.initial_stamp:
            return "stale"
        evidence = dict(facts)
        if phase == "locate" and not self.state.accepted:
            evidence["inventory_complete"] = (
                Counter(x["kind"] for x in view.items) == EXPECTED
            )
        return self.state.observe(part, phase, version, view.stamp_s, evidence)

    def complete(self, checks):
        return self.state.complete(checks)
