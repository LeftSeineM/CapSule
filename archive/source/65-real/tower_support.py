"""PlaceOnSupport: local board geometry and held-object feedback. No actuator calls."""
from dataclasses import dataclass
import math

import cv2
import numpy as np

from board_access import outline
from robot import fk, solve
from align import Align, residual
from tower_offline import normalize, relative_goal, support_geometry
from tower_perception import depth_geometry


def decode_depth(raw):
    start = raw.index(b"\x89PNG\r\n\x1a\n")
    depth = cv2.imdecode(np.frombuffer(raw[start:], np.uint8), cv2.IMREAD_UNCHANGED)
    if depth is None:
        raise ValueError("invalid depth PNG")
    depth_geometry(depth)
    return depth


def board_surface(depth, goal, dims):
    """Estimate visible width from several local strips. Coordinates in metres."""
    model = depth_geometry(depth)
    top = goal["support_z"] + dims[2]
    z = model.origin[2] + model.rays[:, :, 2] * depth
    mask = (depth > 0) & (np.abs(z - 1000 * top) < 9)
    xy = (model.origin[:2] + model.rays[mask, :2] * depth[mask, None]) / 1000
    axis = normalize(goal["axis"])
    across = np.array([axis[1], -axis[0]])
    center = np.array(goal["center"][:2])
    delta = xy - center
    u, v = delta @ axis, delta @ across
    length, width = dims[:2]
    # The central region avoids the hands. Keep only occupied strips, so gaps
    # between unrelated surfaces cannot masquerade as a wide continuous board.
    strips = []
    for at in np.linspace(-.24, .24, 7) * length:
        select = (np.abs(u - at) < .038 * length) & (np.abs(v) < width * 1.45)
        if select.sum() < 24:
            continue
        line = np.sort(v[select])
        pieces = np.split(line, np.where(np.diff(line) > .008)[0] + 1)
        piece = max(pieces, key=len)
        if len(piece) < 24:
            continue
        lo, hi = np.percentile(piece, [3, 97])
        strips.append((at, (lo + hi) / 2, hi - lo))
    if len(strips) < 4:
        return dict(status="unseen", strips=len(strips))
    rows = np.asarray(strips)
    visible_width = float(np.median(rows[:, 2]))
    stats = dict(width_mm=round(visible_width * 1000, 2), strips=len(rows))
    valid = rows[(rows[:, 2] > .68 * width) & (rows[:, 2] < 1.24 * width)]
    if len(valid) < 4 or np.ptp(valid[:, 0]) < .22 * length:
        return dict(status="narrow_or_occluded", **stats)
    slope, shift = np.polyfit(valid[:, 0], valid[:, 1], 1)
    if np.max(np.abs(valid[:, 1] - slope * valid[:, 0] - shift)) > .007:
        return dict(status="ambiguous_edges", **stats)
    along = normalize(axis + slope * across)
    origin = center + shift * across
    projected = (xy - origin) @ along
    lateral = (xy - origin) @ np.array([along[1], -along[0]])
    on_surface = (np.abs(lateral) < .51 * width) & (np.abs(projected) < .67 * length)
    if on_surface.sum() < 60:
        return dict(status="ends_uncertain", **stats)
    bounds = np.percentile(projected[on_surface], [1, 99])
    stats["span_mm"] = round(float(np.ptp(bounds) * 1000), 2)
    if not .86 * length < np.ptp(bounds) < length * 1.10:
        return dict(status="ends_uncertain", **stats)
    height = z[mask][on_surface] / 1000
    ends = []
    for sign in (-1, 1):
        samples = height[projected[on_surface] * sign > .32 * length]
        if len(samples) < 20:
            return dict(status="ends_uncertain", **stats)
        ends.append(float(np.median(samples)))
    mid = origin + along * bounds.mean()
    return dict(status="surface", center=[*mid, float(np.median(height))],
                axis=along.tolist(), end_top_m=ends, **stats)


def servo_candidate(q, measured, goal, sides=(0, 1)):
    """Keep the original board API for callers with a validated in-hand surface."""
    if measured["status"] != "surface":
        raise ValueError("missing in-hand pose")
    return Align(5., 5.).candidate(q, measured, goal, sides, fk, solve)


@dataclass
class PlaceOnSupport:
    skill: object
    observed: dict
    uncertainty_mm: float
    span: float | None = None
    first: str | None = None

    def __post_init__(self):
        if not np.isfinite(self.uncertainty_mm) or self.uncertainty_mm < 0:
            raise ValueError("unknown uncertainty")
        self.bases = [self.observed[k] for k in self.skill.supports]
        if not all(base.get("placed") is True for base in self.bases):
            raise ValueError("unverified support")
        self.goal = relative_goal(self.skill, self.observed, self.span, self.first)
        self.dims = self.observed[self.skill.part]["dims"]
        self.reference = None

    def assess(self, surface):
        if surface.get("status") != "surface":
            return dict(action="observe", reason=surface["status"])
        delta, turn = residual(self.goal, surface)
        part = dict(center=surface["center"], axis=surface["axis"], dims=self.dims)
        edges = np.array(surface["end_top_m"])
        if edges.shape != (2,) or not np.isfinite([*edges, *surface["center"], *delta, turn]).all():
            return dict(action="observe", reason="invalid_geometry")
        contacts = []
        for base in self.bases:
            area, _ = cv2.intersectConvexConvex(outline(part), outline(base))
            smaller = min(np.prod(self.dims[:2]), np.prod(base["dims"][:2]))
            contacts.append(round(float(area / (1e6 * smaller)), 4))
        margin_ok = support_geometry(part, self.bases, self.uncertainty_mm)
        result = dict(delta_mm=(delta * 1000).round(2).tolist(), yaw_deg=round(math.degrees(turn), 2),
                      overlap=contacts, support_margin_ok=bool(margin_ok))
        if np.ptp(edges) > .006:
            return dict(action="observe", reason="tilted_or_occluded", **result)
        alignment = Align(min(self.dims[1]*250,18.), 8.).evaluate(surface,self.goal)
        if alignment["action"] == "replan":
            return dict(action="replan", reason="outside_local_range", **result)
        # A bridge may be slightly off-centre and still span both supports.
        # Test the board centreline at each support, including pose uncertainty.
        axis = normalize(surface["axis"])
        if self.skill.paired:
            margins = []
            for base in self.bases:
                center = np.array(surface["center"][:2])
                offset = np.dot(np.subtract(base["center"][:2], center), axis)
                point = tuple(1000 * (center + offset * axis))
                margins.append(min(cv2.pointPolygonTest(outline(item), point, True)
                                   for item in (part, base)))
            result["centerline_margin_mm"] = np.round(margins, 2).tolist()
            margin_ok = margin_ok and min(margins) > self.uncertainty_mm
            result["support_margin_ok"] = bool(margin_ok)
        if not margin_ok or min(contacts) < .5 or alignment["action"] != "aligned":
            return dict(action="align", reason="support_offset", **result)
        return dict(action="check_contact", **result)

    def check(self, phase, surface):
        """A geometry veto only. Contact, grip, clearance and motion are independent."""
        report = self.assess(surface)
        if phase == "seat":
            self.reference = None
        if report["action"] != "check_contact":
            if phase != "seat":
                report["action"] = "interrupt"
            return report
        expected = self.goal["support_z"] + self.dims[2]
        if np.max(abs(np.array(surface["end_top_m"]) - expected)) > .006:
            return dict(report, action="observe", reason="height")
        if phase == "seat":
            self.reference = np.array(surface["center"])
        elif self.reference is None:
            return dict(report, action="observe", reason="missing_pre_release_reference")
        elif np.linalg.norm(surface["center"] - self.reference) > .006:
            return dict(report, action="interrupt", reason="moved_after_release")
        return report
