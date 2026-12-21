"""Recover the metric board plane in each wrist from complete top outlines.
All lengths here are mm. No actuator or network APIs."""

import numpy as np, cv2
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def norm(v):
    return v / np.linalg.norm(v)


def corners(lines):
    result = []
    for i in range(4):
        p = np.cross(lines[i - 1], lines[i])
        result.append(p[:2] / p[2])
    return np.asarray(result)


def line(x):
    u, v, c, d = cv2.fitLine(x.astype("f"), cv2.DIST_WELSCH, 0, 0.0001, 0.0001).ravel()
    return np.array([v, -u, u * d - v * c])


def outlines(image, threshold=14):
    if image.shape != (480, 640, 3) or image.dtype != np.uint8:
        raise ValueError("native image required")
    b, g, r = image.astype("f").transpose(2, 0, 1)
    region = ((r - b >= threshold) & (r > 60)).astype("uint8")
    mask = cv2.morphologyEx(region, cv2.MORPH_CLOSE, np.ones((5, 5), "uint8"))
    _, ids, stats, _ = cv2.connectedComponentsWithStats(mask)
    for i, (x, y, w, h, area) in enumerate(stats[1:], start=1):
        if not (
            h >= 165
            and 45 <= w <= 155
            and h > 2.2 * w
            and area > 0.48 * h * w
            and 3 < x < x + w < 637
            and 3 < y < y + h < 477
        ):
            continue
        m = ids == i
        xx = np.flatnonzero(m.any(axis=0))
        yy = np.flatnonzero(m.any(axis=1))
        lo = m.argmax(1)
        hi = 639 - m[:, ::-1].argmax(1)
        up = m.argmax(0)
        bt = 479 - m[::-1].argmax(0)
        xx1 = xx[up[xx] < y + h * 0.12]
        xx2 = xx[bt[xx] > y + h * 0.88]
        if min(len(xx1), len(xx2)) < 25:
            continue

        def inner(a):
            return a[round(0.12 * len(a)) : round(0.88 * len(a))]

        xx1, xx2, yy = map(inner, [xx1, xx2, yy])
        yield [
            np.c_[xx1, up[xx1] - 0.5],
            np.c_[hi[yy] + 0.5, yy],
            np.c_[xx2, bt[xx2] + 0.5],
            np.c_[lo[yy] - 0.5, yy],
        ], dict(bbox=[x, y, w, h], area=area)


def refine(im, edges):
    # Use the original area only to initialize. Estimate the sub-pixel color transition
    # along the local image scan, over a fixed search radius. Mildly suppress grain.
    img = im.astype("f")
    chroma = cv2.GaussianBlur(img[:, :, 2] - img[:, :, 0], (5, 5), 1.15)
    lum = cv2.GaussianBlur(img.mean(axis=2), (5, 5), 1.15)
    out = []
    for i, pts in enumerate(edges):
        xy = np.rint(pts).astype(int)
        direction = np.array([[0, 1], [-1, 0], [0, -1], [1, 0]])[i]
        dx = np.arange(-6, 7)
        xy = xy[:, None, :] + direction * dx[:, None]

        def vals(delta):
            p = xy + direction * delta
            v, u = p[:, :, 0].clip(0, 639), p[:, :, 1].clip(0, 479)
            return chroma[u, v], lum[u, v]

        inside, g1 = vals(2)
        outside, g0 = vals(-2)
        diff = inside - outside
        score = np.maximum(diff, 0) + 0.36 * np.minimum(abs(g1 - g0), 55)
        score[:, [0, -1]] = 0
        k = score.argmax(1)
        ok = score.max(1) > 4
        if ok.sum() < 0.45 * len(pts):
            out.append(pts)
            continue
        indices = np.arange(len(pts))
        l, m, r = [score[indices, k + i] for i in [-1, 0, 1]]
        offset = (r - l) * 0.5 / np.maximum(2 * m - l - r, 0.01)
        refined = xy[indices, k] + offset[:, None] * direction
        out.append(refined[ok])
    return out


def estimate(im, K, dist, initial_vertical, kind="long", threshold=14):
    dims = {"long": (66.0, 376.0), "short": (66.0, 244.0)}
    width, length = dims[kind]
    if (
        not np.isfinite(initial_vertical).all()
        or abs(np.linalg.norm(initial_vertical) - 1) > 0.001
    ):
        raise ValueError("normal required")
    opts = []
    for edges, meta in outlines(im, threshold):
        edges = refine(im, edges)
        xy = [
            cv2.fisheye.undistortPoints(
                pt.astype(float).reshape(-1, 1, 2), K, dist
            ).reshape(-1, 2)
            for pt in edges
        ]
        if any(not np.isfinite(a).all() or np.max(abs(a)) > 4 for a in xy):
            continue
        pts = corners([line(x) for x in xy])
        if not np.isfinite(pts).all() or not cv2.isContourConvex(pts.astype("f")):
            continue
        shape = np.array([[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]], float) * [
            width / 2,
            length / 2,
            0,
        ]
        ok, rv, tv, _ = cv2.solvePnPGeneric(
            shape, pts, np.eye(3), None, flags=cv2.SOLVEPNP_IPPE
        )
        if not ok:
            continue

        def residual(p):
            local = shape @ Rotation.from_rotvec(p[:3]).as_matrix().T + p[3:]
            uv = local[:, :2] / np.maximum(local[:, 2:], 10.0)
            diff = np.roll(uv, -1, axis=0) - uv
            n = (
                diff[:, ::-1]
                * [1, -1]
                / np.maximum(np.linalg.norm(diff, axis=1, keepdims=True), 1e-8)
            )
            return (
                np.concatenate(
                    [
                        ((xy[i] - uv[i]) @ n[i]) * np.sqrt(100 / len(xy[i]))
                        for i in range(4)
                    ]
                )
                * K[0, 0]
            )

        results = []
        for r, t in zip(rv, tv):
            if not np.isfinite(r).all() or not np.isfinite(t).all():
                continue
            sol = least_squares(
                residual,
                np.r_[r.ravel(), t.ravel()],
                loss="soft_l1",
                f_scale=1.2,
                max_nfev=45,
            )
            R = Rotation.from_rotvec(sol.x[:3]).as_matrix()
            normal = -R[:, 2]
            origin = sol.x[3:]
            local = shape @ R.T + origin
            height = -normal @ origin
            ang = np.degrees(np.arccos(np.clip(normal @ initial_vertical, -1, 1)))
            residuals = abs(residual(sol.x))
            p90 = float(np.percentile(residuals, 90))
            if (
                local[:, 2].min() <= 40
                or not (100 < height < 450)
                or ang > 18
                or p90 > 4
            ):
                continue
            uv = cv2.fisheye.projectPoints(
                local.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), K, dist
            )[0].reshape(-1, 2)
            results.append(
                dict(
                    **meta,
                    kind=kind,
                    height_mm=height,
                    normal=normal,
                    center_mm=origin,
                    angle_deg=ang,
                    p90=p90,
                    median=np.median(residuals),
                    corners=uv
                )
            )
        if results:
            results.sort(key=lambda x: x["p90"])
            if (
                len(results) > 1
                and results[1]["p90"] - results[0]["p90"] < 0.2
                and abs(results[1]["height_mm"] - results[0]["height_mm"]) > 4
            ):
                continue
            opts.append(results[0])
    if len(opts) != 1:
        raise ValueError("no unique complete rectangle")
    return opts[0]


def estimate_robust(im, K, dist, initial_vertical, kind="long"):
    results = []
    for th in (11, 14, 17):
        try:
            results.append(estimate(im, K, dist, initial_vertical, kind, th))
        except (ValueError, cv2.error):
            pass
    if len(results) < 2:
        raise ValueError("insufficient independent threshold support")
    heights = [x["height_mm"] for x in results]
    if np.ptp(heights) > 12:
        raise ValueError("threshold-dependent outline")
    best = min(results, key=lambda x: abs(x["height_mm"] - np.median(heights)))
    return dict(
        best,
        threshold_span_mm=np.ptp(heights),
        height_mm=np.median(heights),
        tests=len(heights),
    )


def motion_reference(side, lower, upper, dz_mm, signature):
    """Per-side optical scale between two high, unloaded poses only.
    'dz_mm' is the observed TCP change, never the requested arm motion.
    """
    lo, hi = map(float, (lower, upper))
    if side not in ("left", "right") or not isinstance(signature, str) or not signature:
        raise ValueError("side or reference id")
    if not np.isfinite([lo, hi, dz_mm]).all() or not (
        150 < lo < hi < 340 and 35 <= hi - lo <= 80 and 0.80 < dz_mm / (hi - lo) < 1.2
    ):
        raise ValueError("unusable baseline")
    return dict(
        side=side,
        signature=signature,
        lo=lo,
        hi=hi,
        scale=dz_mm / (hi - lo),
        absolute_valid=False,
    )


def relative_height(
    ref, side, signature, measurements, drift_mm, rotation_deg, opening_change_rad
):
    """Validation-only interpolation. Image evidence must come from one stationary pose.
    No recommendation of grasp clearance, no prediction outside the observed span.
    """
    if (ref["side"], ref["signature"]) != (side, signature):
        raise ValueError("stale or wrong wrist")
    if not (
        0 <= drift_mm < 4 and 0 <= rotation_deg < 2 and 0 <= opening_change_rad < 0.015
    ):
        raise ValueError("changed projection geometry")
    if len(measurements) < 3:
        raise ValueError("need at least three consistent images")
    for m in measurements:
        if m.get("kind") != "long" or not (
            0 <= m["threshold_span_mm"] <= 12
            and 0 <= m["p90"] <= 4
            and 0 <= m["angle_deg"] <= 10
            and m["tests"] >= 2
        ):
            raise ValueError("unreliable outline")
    h = np.array([m["height_mm"] for m in measurements])
    if np.ptp(h) > 7 or not np.isfinite(h).all():
        raise ValueError("unstable measurement")
    value = float(np.median(h))
    if not ref["lo"] <= value <= ref["hi"]:
        raise ValueError("extrapolation prohibited")
    return dict(
        change_mm=(value - ref["lo"]) * ref["scale"],
        observed_range_mm=float(np.ptp(h)),
        absolute_height_mm=None,
        motion_authorized=False,
    )
