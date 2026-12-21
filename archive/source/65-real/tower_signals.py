"""Small perception and progress checks on real archived observations only.

Inputs carry no trial identifiers or labels. Outputs are diagnostics, never motion grants.
"""

from collections import deque
from dataclasses import dataclass, field
import numpy as np
import cv2

from robot import DIMS, fk
from vision import rectangle
from tower_perception import depth_geometry, wood


def acute_angle(axis):
    return float((np.degrees(np.arctan2(axis[1], axis[0])) + 90) % 180 - 90)


def roof_view(image):
    """An image alignment cue only. The two end faces are not recovered in 3D."""
    b, g, r = image.astype(np.float32).transpose(2, 0, 1)
    mask = ((g > b * 1.05) & (g > r * 1.2) & (g > 25)).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, ids, stats, centers = cv2.connectedComponentsWithStats(mask)
    candidates = []
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if (
            area < image.shape[0] * image.shape[1] * 0.001
            or min(x, y) < 2
            or x + w >= mask.shape[1] - 1
            or y + h >= mask.shape[0] - 1
        ):
            continue
        pts = np.argwhere(ids == i)[:, ::-1].astype(np.float32)
        box = cv2.minAreaRect(pts)
        angle = (box[2] + 45) % 90 - 45
        candidates.append(
            dict(
                center=centers[i].tolist(),
                angle=float(angle),
                polygon=cv2.boxPoints(box).tolist(),
                area=int(area),
            )
        )
    if len(candidates) != 1:
        return None
    return candidates[0]


def fingers(gray):
    """Find the inner finger boundaries in both sides of the lower image."""
    h, w = gray.shape
    yy = np.arange(round(h * 0.59), round(h * 0.73), 4)
    pairs = []
    for row in yy:
        values = np.median(gray[row - 3 : row + 4], axis=0)
        regions = np.diff(np.r_[0, (values < 75).astype(np.int8), 0])
        left, right = np.where(regions == 1)[0], np.where(regions == -1)[0]
        ok = (right - left) > 0.06 * w
        a = right[ok & (right < w * 0.47) & (right > w * 0.16)]
        b = left[ok & (left > w * 0.53) & (left < w * 0.84)]
        if len(a) and len(b):
            pairs.append((max(a), min(b), row))
    if len(pairs) < len(yy) * 0.4:
        return None
    return np.median(pairs, axis=0)


def edge_line(points):
    if len(points) < 6:
        return None
    x, y = np.asarray(points, float).T
    if np.ptp(y) < 32:
        return None
    # Median slope of well-separated rows suppresses knots and shadows.
    dx = x[:, None] - x
    dy = y[:, None] - y
    ok = dy > 25
    slope = np.median(dx[ok] / dy[ok])
    offset = np.median(x - slope * y)
    keep = np.abs(x - slope * y - offset) < 6
    if keep.sum() < 6 or np.ptp(y[keep]) < 32:
        return None
    return np.polyfit(y[keep], x[keep], 1)


def wood_alignment(image, board=True):
    """Fit two edge tracks above the jaws, then project them to the jaw line."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    jaws = fingers(gray)
    if jaws is None:
        return None
    l, r, y0 = jaws
    x0 = (l + r) / 2
    signal = wood(image)
    row_height = round(y0 * 0.018)
    left, right = [], []
    samples = []
    for y in range(round(y0 * 0.4), round(y0 * (0.98 if board else 1.28)), row_height):
        band = signal[y - 3 : y + 4].mean(axis=0)
        intensity = gray[y - 3 : y + 4].mean(axis=0)
        hits = ((band > (12 if board else 23)) & (intensity > 62)).astype(np.uint8)
        cleaned = cv2.morphologyEx(
            hits[None, :], cv2.MORPH_CLOSE, np.ones((1, 15), np.uint8)
        )[0]
        edges = np.diff(np.r_[0, cleaned.astype(np.int16), 0])
        broad = []
        for a, b in zip(np.where(edges == 1)[0], np.where(edges == -1)[0]):
            if (r - l) * 0.23 < b - a < (r - l) * 1.08 and abs((a + b) / 2 - x0) < (
                r - l
            ) * 0.55:
                broad.append((a, b))
        if broad:
            a, b = min(broad, key=lambda z: abs((z[0] + z[1]) / 2 - x0))
            left.append((a, y))
            right.append((b, y))
            samples.append(y)
    first, second = edge_line(left), edge_line(right)
    if first is None or second is None:
        return None
    y1 = min(samples)
    y2 = y0 if board else min(max(samples), y0)
    if y2 - y1 < 32 or y2 < 0.8 * y0:
        return None
    xa, xb = np.polyval(first, y0), np.polyval(second, y0)
    if (
        xb - xa < (r - l) * 0.28
        or xb - xa > (r - l) * 1.2
        or np.polyval(second - first, y1) < 0
    ):
        return None
    residual = (xa + xb) / 2 - x0
    half_clearance = (r - l - xb + xa) / 2
    angle = np.degrees(np.arctan((first[0] + second[0]) * 0.5))
    edge_gap = min(xa - l, r - xb)
    return dict(
        jaws=jaws.tolist(),
        angle=float(angle),
        gap_px=float(edge_gap),
        center_px=float(residual),
        half_clearance=float(half_clearance),
        polygon=[
            [np.polyval(first, y1), y1],
            [np.polyval(second, y1), y1],
            [np.polyval(second, y2), y2],
            [np.polyval(first, y2), y2],
        ],
    )


def initial_inventory(image):
    """Visible candidates only, before any close-up. Do not assume identity from color."""
    b, g, r = image.astype(np.float32).transpose(2, 0, 1)
    mask = ((r - b > 15) & (r - g > 3) & (r > 95) & (g > b)).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, labels, stats, centers = cv2.connectedComponentsWithStats(mask)
    h, w = mask.shape
    out = []
    for i in range(1, n):
        x, y, bw, bh, area = stats[i]
        if (
            area < h * w * 0.0008
            or min(x, w - x - bw) < w * 0.055
            or y < h * 0.20
            or y + bh >= h - 2
        ):
            continue
        if area / (bw * bh) < 0.35:
            continue
        out.append(
            dict(
                bounds=[int(x), int(y), int(bw), int(bh)],
                center=centers[i].tolist(),
                kind="board" if bw > bh * 2.5 else "wood",
            )
        )
    return dict(objects=out, roof=roof_view(image))


def depth_patches(depth, level_mm, minimum=60):
    """Visible connected top-plane evidence. Never count invisible faces as contacts."""
    model = depth_geometry(depth)
    z = model.origin[2] + model.rays[:, :, 2] * depth
    valid = (depth > 0) & (abs(z - level_mm) < 7)
    closed = cv2.morphologyEx(
        valid.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)
    )
    _, labels, stats, _ = cv2.connectedComponentsWithStats(closed)
    patches = []
    for i in np.flatnonzero(stats[1:, -1] > minimum) + 1:
        selected = valid & (labels == i)
        if selected.sum() < minimum:
            continue
        xy = model.origin[:2] + model.rays[selected, :2] * depth[selected, None]
        if np.linalg.matrix_rank(xy - xy.mean(axis=0)) < 2:
            continue
        center, axis, sizes = rectangle(xy)
        if sizes[0] > 500 or sizes[1] < 12:
            continue
        if axis[1] < 0:
            axis = -axis
        patches.append(
            dict(
                center=center.tolist(),
                axis=axis.tolist(),
                extent=list(sizes),
                height=float(np.median(z[selected])),
                pixels=int(selected.sum()),
            )
        )
    return patches


def parts_at(depth, kind, level_mm):
    size = np.array(DIMS[kind][:2]) * 1000
    out = []
    for patch in depth_patches(depth, level_mm):
        ratio = patch["extent"] / size
        if np.all(ratio > (0.52 if kind == "post" else 0.74)) and np.all(ratio < 1.3):
            out.append(patch)
    return out


def thin_cap(depth, support):
    """Visible top of a thin piece on the measured board, with footprint and height checks."""
    g = depth_geometry(depth)
    z = g.origin[2] + g.rays[:, :, 2] * depth
    top = support["height"] + DIMS["cap"][2] * 1000
    near = (z > top - 3) & (z < top + 7)
    pts = g.origin[:2] + g.rays[near, :2] * depth[near, None]
    pts = pts[np.linalg.norm(pts - support["center"], axis=1) < DIMS["cap"][0] * 900]
    if len(pts) < 150:
        return None
    xy, axis, sizes = rectangle(pts)
    ratio = sizes / (np.array(DIMS["cap"][:2]) * 1000)
    if min(ratio) < 0.55 or max(ratio) > 1.45:
        return None
    return dict(
        center=xy.tolist(),
        axis=axis.tolist(),
        extent=sizes,
        height=top,
        pixels=len(pts),
    )


def tool_pair(q):
    return np.array([fk(i, arm)[0] for i, arm in enumerate(q)]) * 1000


def motion_profile(command):
    """Kinematic descriptors of a submitted two-arm segment, all before execution."""
    q = np.asarray(command["path"])
    poses = np.array([tool_pair(pair) for pair in q])
    rel = poses[:, 0] - poses[:, 1]
    delta = poses[-1] - poses[0]
    joint_range = np.abs(np.diff(q, axis=0)).max(axis=(1, 2))
    displacement = np.linalg.norm(np.diff(poses.mean(axis=1), axis=0), axis=1)
    if command["op"] == "paired":
        duration = np.maximum.reduce(
            (
                np.full(len(displacement), 0.42),
                1.85 * displacement / (1000 * command["speed_mps"]),
                1.85 * joint_range / 0.22,
            )
        )
    else:
        duration = np.maximum(0.6, 1.875 * joint_range / command["speed"])
    return dict(
        z_mm=delta[:, 2].tolist(),
        rel_height_mm=float(rel[0, 2]),
        span_mm=float(np.linalg.norm(rel[0])),
        duration=float(duration.sum()),
        average_mm_s=float(displacement.sum() / duration.sum()),
        relative_change_mm=float(np.max(np.linalg.norm(rel - rel[0], axis=1))),
    )


def grip_assessment(grip, kind):
    """Diagnostic envelopes, never sufficient for an acceptance."""
    limits = {
        "long": (0.42, 0.56),
        "short": (0.42, 0.56),
        "post": (0.27, 0.39),
        "cap": (0.30, 0.48),
        "roof": (0.29, 0.48),
    }
    lo, hi = limits[kind]
    values = np.asarray(grip)
    if not np.isfinite(values).all() or values.size != (
        2 if kind in ("long", "short") else 1
    ):
        return "missing"
    if not np.all((values >= lo) & (values <= hi)):
        return "outside"
    return "test_lift"


@dataclass
class PairMonitor:
    """Read-only consumer of one recorded command. Monotonic samples only."""

    window_s: float = 0.85
    min_change: float = 0.01
    samples: deque = field(default_factory=deque)
    last: float = -np.inf
    segment: int = -1

    def update(self, sample):
        now = sample["monotonic"]
        phase = sample["u"]
        index = sample["segment"]
        grips = np.asarray(sample["grip"])
        err = np.asarray(sample["relative_error"])
        tcp = np.asarray(sample["tcp"])
        if (
            grips.shape != (2,)
            or err.shape != (3,)
            or tcp.shape != (2, 3)
            or not np.isfinite([*grips, *err, *tcp.ravel(), now, phase]).all()
            or now <= self.last
            or index < self.segment
            or not 0 <= phase <= 1
        ):
            return "invalid"
        if index != self.segment or now - self.last > 0.35:
            self.samples.clear()
        self.last = now
        self.segment = index
        if np.min(grips) < 0.40 or np.max(grips) > 0.56 or np.linalg.norm(err) > 0.012:
            return "loss_risk"
        if self.samples and phase < self.samples[-1][1] - 1e-5:
            return "invalid"
        self.samples.append((now, phase, tcp.mean(axis=0)))
        while len(self.samples) > 1 and self.samples[1][0] <= now - self.window_s:
            self.samples.popleft()
        t, u, xyz = self.samples[0]
        if now - t >= self.window_s and phase - u < self.min_change and phase < 0.995:
            if np.linalg.norm(xyz - self.samples[-1][2]) < 0.0006:
                return "stalled"
        return "tracking"


def feedback_rate_limit(previous, requested, progress, length, error, lead=0.004):
    """Bound a scalar phase proposal at the original lead limit, without executing it."""
    if (
        not np.isfinite([previous, requested, progress, length, error, lead]).all()
        or length <= 0
        or lead <= 0
    ):
        raise ValueError("invalid phase input")
    if not 0 <= previous <= requested <= 1 or error < 0:
        raise ValueError("invalid phase order")

    def smooth(u):
        return u**3 * (10 + u * (-15 + 6 * u))

    bound = (max(progress, 0) + lead) / length
    if error >= 0.008 or smooth(previous) >= bound:
        return previous
    if smooth(requested) <= bound:
        return requested
    lo, hi = previous, requested
    for _ in range(20):
        mid = (lo + hi) / 2
        if smooth(mid) <= bound:
            lo = mid
        else:
            hi = mid
    return lo
