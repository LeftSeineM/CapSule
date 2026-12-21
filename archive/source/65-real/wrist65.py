"""Offline near-field long-board localization. No robot, bus or motion interfaces.
The fit only uses the area above the fingers. Two edges at the pinch line are
reserved for a separate check. Image-space gaps are not physical clearances.
"""

import cv2
import numpy as np
from localize65 import Pose, unit, rays_from_pixels
from tower_signals import fingers
from tower_perception import Wrist
from robot import DIMS


def check(condition, reason):
    if not condition:
        raise ValueError(reason)


def scan(im, jaws):
    """Track continuous wood spans above the jaws by chroma; refine transitions."""
    a, b, y = jaws
    cx = 0.5 * (a + b)
    chroma = im[:, :, 2].astype("f") - im[:, :, 0].astype("f")
    mask = (chroma > 13) & (im[:, :, 2] > 70) & (im[:, :, 1] > 50)
    mask = cv2.morphologyEx(
        mask.astype("uint8"), cv2.MORPH_CLOSE, np.ones((3, 13), "uint8")
    )
    yset = np.arange(int(y * 0.36), int(y * 0.8), 3)
    rows = mask[yset]
    edge = np.diff(np.pad(rows.astype("i"), ((0, 0), (1, 1))), axis=1)
    ii, x1 = np.nonzero(edge > 0)
    _, x2 = np.nonzero(edge < 0)
    valid = (
        (x1 > 12)
        & (x2 < 628)
        & (x2 - x1 > 0.24 * (b - a))
        & (x2 - x1 < 1.1 * (b - a))
        & (abs((x1 + x2) * 0.5 - cx) < 0.52 * (b - a))
    )
    line = cv2.GaussianBlur(chroma, (7, 7), 1.4)
    grad = line[:, 6:] - line[:, :-6]
    result = []
    for i in np.unique(ii[valid]):
        ids = np.flatnonzero((ii == i) & valid)
        if len(ids) != 1:
            continue
        j = ids[0]
        l, r = x1[j], x2[j]
        row = yset[i]
        choices = np.array([l, r])[:, None] + np.arange(-7, 8)
        strength = grad[row, choices - 3] * np.array([[1], [-1]])
        strong = strength.max(1) > 7
        if not np.all(strong):
            continue
        result.append([row, *choices[np.arange(2), strength.argmax(1)]])
    check(len(result) >= 17, "insufficient_two_edges")
    return np.array(result)


def visible_pair(im, jaws):
    """Withheld rows: direct gradient measurement inside the open jaw gap."""
    a, b, y = np.rint(jaws).astype(int)
    xx = np.arange(a + 8, b - 7)
    check(len(xx) > 50, "narrow_image_gap")
    img = im.astype("f")
    strip = img[y - 10 : y + 11, :, 2] - img[y - 10 : y + 11, :, 0]
    trace = np.median(strip, axis=0)
    # A knot can be the strongest edge on the board. Score both transitions
    # together by inside/outside contrast, with separated, unoccluded background.
    trace = cv2.GaussianBlur(trace[None, :], (7, 1), 1.2)[0]
    grad = trace[xx + 5] - trace[xx - 5]
    score = np.clip(trace, 0, 22) - 13.0
    total = np.r_[0.0, np.cumsum(score)]
    left = xx[(grad > 5) & (xx < (a + b) * 0.5)]
    right = xx[(grad < -5) & (xx > (a + b) * 0.5)]
    if len(left) == 0 or len(right) == 0:
        return None
    lengths = right[None, :] - left[:, None]
    obj = 2 * (
        np.minimum(grad[left - xx[0]], 18)[:, None]
        - np.maximum(grad[right - xx[0]], -18)[None, :]
    )
    obj += 0.2 * (total[right][None, :] - total[left][:, None])
    obj[(lengths < 0.29 * (b - a)) | (lengths > 0.96 * (b - a))] = -np.inf
    if not np.isfinite(obj.max()):
        return None
    i, j = np.unravel_index(obj.argmax(), obj.shape)
    l, r = left[i], right[j]
    if (
        np.median(trace[l + 3 : r - 3]) < 13
        or max(np.median(trace[a + 3 : l - 1]), np.median(trace[r + 1 : b - 2])) > 16
    ):
        return None
    return np.array([l, r], float)


def wrist_local(im, joints, side, top_m):
    """Estimate visible board section, transverse coordinate and projected centering.
    The wrist image drives the fit. Depth-plane height only defines map scale.
    """
    check(side in ("left", "right"), "side")
    check(
        isinstance(im, np.ndarray)
        and im.shape == (480, 640, 3)
        and im.dtype == np.uint8,
        "native_wrist_required",
    )
    check(np.isfinite(top_m) and 0.7 < top_m < 0.95, "bad_plane")
    jaw = fingers(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY))
    check(jaw is not None, "missing_fingers")
    a, b, y = jaw
    check(175 < b - a < 295 and abs((a + b) * 0.5 - 320) < 35, "inconsistent_fingers")
    w = Wrist((im, joints), side)
    pose = Pose(w.eye, w.rot)
    check(0.06 < pose.origin[2] - top_m < 0.29, "distance")

    def metric(uv):
        rays = rays_from_pixels(uv, w.k, w.dist, True)
        points = pose.plane(rays, [0, 0, 1], [0, 0, top_m])
        return (points[:, :2] - w.tcp[:2]) @ np.stack([w.right, w.down]).T * 1000

    from track65 import rails, confirm

    try:
        samples = scan(im, jaw)
        uv = np.stack([samples[:, 1:], np.repeat(samples[:, :1], 2, axis=1)], axis=-1)
        xy = metric(uv).reshape(-1, 2, 2)
        # Parallel rails; use independent robust line estimates to reject wedges.
        keep = np.ones(len(xy), bool)
        for _ in range(3):
            check(keep.sum() >= 15 and np.ptp(samples[keep, 0]) >= 68, "short_tracks")
            fits = np.array(
                [np.polyfit(x[keep, 1], x[keep, 0], 1) for x in xy.transpose(1, 0, 2)]
            )
            err = abs(xy[:, :, 0] - xy[:, :, 1] * fits[:, 0] - fits[:, 1])
            keep = np.max(err, axis=1) < 2.5
        check(
            keep.sum() >= 15 and keep.mean() > 0.55 and np.ptp(samples[keep, 0]) >= 68,
            "unstable_tracks",
        )
        check(
            abs(np.diff(np.arctan(fits[:, 0]))[0]) < np.deg2rad(7), "diverging_tracks"
        )
        slope = fits[:, 0].mean()
        check(abs(slope) < 0.38, "angle_outside_scope")
        u = unit([1, -slope])
        lo, hi = np.median(xy[keep] @ u, axis=0)
        width = hi - lo
        tracks = int(keep.sum())
        method = "spans"
    except ValueError:
        pair = rails(im, jaw, metric)
        slope = float(np.mean([p[0] for p in pair]))
        u = unit([1, -slope])
        lo, hi = [p[1] * u[0] for p in pair]
        tracks = int(min(p[2] for p in pair))
        method = "rail_votes"
        width = hi - lo
    nominal = DIMS["long"][1] * 1000
    check(abs(width / nominal - 1) < 0.26, "inconsistent_width")
    # Intersect fitted edges with rays on the observed jaw row. Units remain image pixels.
    line = np.arange(60.0, 581.0)
    strip = metric(np.c_[line, np.full(line.shape, y)]) @ u
    check(
        np.all(np.diff(strip) > 0) and strip[0] < lo < hi < strip[-1],
        "ambiguous_intersection",
    )
    l, r = np.interp([lo, hi], strip, line)
    check(0.26 < (r - l) / (b - a) < 1.10, "unexpected_apparent_width")
    cx = (l + r) * 0.5
    direct = visible_pair(im, jaw)
    mismatch = None if direct is None else float(np.max(abs(direct - [l, r])))
    axis = unit(w.right - slope * w.down)
    center = w.tcp[:2] + axis * (lo + hi) * 0.0005
    z_from_width = w.eye[2] - (w.eye[2] - top_m) * nominal / width
    return dict(
        jaws=jaw,
        edges_px=[l, r],
        direct_px=direct,
        disagreement_px=mismatch,
        center_px=cx - (a + b) * 0.5,
        gaps_px=[l - a, b - r],
        track_rows=tracks,
        method=method,
        support=confirm(im, jaw, metric, u, [lo, hi]),
        angle_deg=float(np.rad2deg(np.arctan(slope))),
        width_mm=width,
        center_xy_m=center,
        across=axis,
        implied_height_delta_mm=(z_from_width - top_m) * 1000,
        top_m=top_m,
        eye=w.eye,
        R=w.rot,
        tcp=w.tcp,
        along_known=False,
        **{"motion_authorized": False}
    )


def assess(im, joints, side, top_m):
    try:
        d = wrist_local(im, joints, side, top_m)
        if d["support"] is not None and (
            d["disagreement_px"] is None or d["disagreement_px"] > 7
        ):
            return dict(d, status="supported_tracks_only", reason="local_support_only")
        if d["direct_px"] is None:
            return dict(d, status="observe", reason="unverified_at_jaws")
        if d["disagreement_px"] > 7:
            return dict(d, status="observe", reason="jaw_row_conflict")
        return dict(d, status="image_only")
    except (
        KeyError,
        TypeError,
        IndexError,
        ValueError,
        cv2.error,
        np.linalg.LinAlgError,
    ) as exc:
        return dict(status="observe", reason=str(exc), motion_authorized=False)
