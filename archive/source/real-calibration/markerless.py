"""Local wrist registration from rigid objects. No tag, checkerboard or manual input.
Use the same pre-approach RGB-D scene as the camera trial. The masks are a
wood-on-white model. Semantic shape and segmentation changes must be rechecked.
"""

from datasets import *
from scipy.optimize import least_squares
from scipy.ndimage import map_coordinates
from threadpoolctl import threadpool_limits
from time import perf_counter


def wood_mask(im):
    b, g, r = im.astype("f").transpose(2, 0, 1)
    rough = ((r - b > 12) & (r > 75) & (g > b)).astype("uint8")
    mask = cv2.morphologyEx(rough, cv2.MORPH_CLOSE, np.ones((5, 5), "uint8"))
    n, index, stats, _ = cv2.connectedComponentsWithStats(mask)
    keep = stats[:, 4] > 300
    keep[0] = False
    return keep[index].astype(np.uint8)


def vertices(b):
    a = np.asarray(b["axis"], float)
    a = a / np.linalg.norm(a)
    x, y, h = b["dims"]
    d = np.r_[a[1], -a[0]]
    return np.array(
        [
            [
                *(np.asarray(b["center"][:2]) + i * x * a * 0.5 + j * y * d * 0.5),
                b["support_z"] + k * h,
            ]
            for i in (-1, 1)
            for j in (-1, 1)
            for k in (0, 1)
        ]
    )


def silhouette(v, cam):
    loc = cam.local(v)
    if loc[:, 2].min() < 0.04:
        return None
    hull = cv2.convexHull(
        (loc[:, :2] / loc[:, 2:]).astype("f"), returnPoints=False
    ).ravel()
    pts = []
    for i, j in zip(hull, np.roll(hull, -1)):
        pts.append(
            v[i]
            + (v[j] - v[i])
            * np.linspace(0.04, 0.96, max(5, int(np.linalg.norm(v[i] - v[j]) / 0.003)))[
                :, None
            ]
        )
    return np.vstack(pts)


def outline_fit(im, prior, objects, side, anchor_mask=None):
    mask = wood_mask(im) if anchor_mask is None else anchor_mask
    if mask.sum() < 1800 or mask.mean() > 0.6:
        raise ValueError("segmentation coverage")
    edt = cv2.distanceTransform(1 - mask, cv2.DIST_L2, 5) - cv2.distanceTransform(
        mask, cv2.DIST_L2, 5
    )
    field = cv2.GaussianBlur(edt, (5, 5), 1.1)
    blocks = {}
    for k, obj in objects.items():
        contour = silhouette(vertices(obj), prior)
        if contour is None:
            continue
        pixels = native_pixels(prior, contour, side)
        x, y = pixels.T
        select = (x >= 24) & (x < 616) & (y >= 22) & (y < 458)
        # Native wrist's own open fingers obscure the bottom side regions.
        select &= ~((y > 247) & ((x < 213) | (x > 422)))
        if select.sum() >= 16:
            blocks[k] = contour[select]
    if len(blocks) < 3:
        raise ValueError("need three distinct silhouettes")
    coords = np.vstack(list(blocks.values()))

    def projection(d):
        return native_pixels(prior.updated(d), coords, side)

    def err(d):
        uv = projection(d)
        delta = map_coordinates(field, uv[:, ::-1].T, order=1, mode="nearest")
        return np.r_[delta, d[:3] * 130, d[3:] * 38]

    lim = np.array([0.06] * 3 + [0.22] * 3)
    d = np.zeros(6)
    for soft in (12.0, 3.0, 1.5):
        opt = least_squares(
            err,
            d,
            bounds=(-lim, lim),
            loss="soft_l1",
            f_scale=soft,
            max_nfev=70,
            diff_step=None,
            jac="3-point",
            x_scale="jac",
        )
        d = opt.x
    residual = abs(err(d)[:-6])
    init = abs(err(np.zeros(6))[:-6])
    details = {}
    step = 0
    for k, v in blocks.items():
        e = residual[step : step + len(v)]
        details[k] = dict(
            count=len(v),
            median_px=float(np.median(e)),
            fraction_within_4px=float(np.mean(e < 4)),
        )
        step += len(v)
    return prior.updated(d), dict(
        correction=d,
        fit=details,
        median_before=float(np.median(init)),
        median_after=float(np.median(residual)),
        p90=float(np.percentile(residual, 90)),
        solver_converged=bool(opt.success),
        bound_ratio=float(np.max(abs(d) / lim)),
        condition=float(np.linalg.cond(opt.jac[:-6])),
    )


def initial_scene(r, f):
    from tower_cycle import inventory

    floor, items = inventory(f["head"], decode_depth(f["depth"]))
    return {f"{a['kind']}_{i}": a for i, a in enumerate(items)}


def run():
    from cross_study import landmarks, VIEWS, px
    from bundle import assess, SCREWS, HOLD_HEAD

    init0, f0 = list(captures("initial"))[-1]
    objs = initial_scene(init0, f0)
    print("observed", [(k, np.round(v["center"], 3)) for k, v in objs.items()])
    out = dict(scene=objs, views={}, pairs=[])
    # Labels are used exclusively after pose fitting, by the evaluator below.
    for k in VIEWS:
        r, f = list(captures(k))[-1]
        a = wrist(r["state"]["positions"])
        im = rgb(f["left"])
        start = perf_counter()
        c, info = outline_fit(im, a, objs, "left")
        out["views"][k] = dict(
            **info, origin=c.origin, R=c.R, seconds=perf_counter() - start
        )
        print(
            k,
            round(info["median_before"], 2),
            round(info["median_after"], 2),
            np.round(info["correction"], 3),
            {k: round(v["median_px"], 1) for k, v in info["fit"].items()},
        )
    (_, u), (pts, v) = landmarks()
    m = load(T / "65_1219交叉测高_回执.json")["manual_pixels"]
    for i, k in enumerate(VIEWS):
        data = out["views"][k]
        c = Pose(data["origin"], data["R"])
        data["test_px"] = px(c, pts, v[:, i + 1])
        print(k, "knots", data["test_px"].round(2))
    for i, j in [(0, 1), (0, 2), (1, 2)]:
        cameras = [
            Pose(out["views"][VIEWS[t]]["origin"], out["views"][VIEWS[t]]["R"])
            for t in (i, j)
        ]
        target = load(T / "65_1219交叉测高_回执.json")["stages"]["view1"]["board"][
            "center"
        ][2]
        pair = dict(
            pair=[i + 1, j + 1],
            knots=assess(
                cameras, v[:, [i + 1, j + 1]].transpose(1, 0, 2), v[:, 0], target
            ),
            screws=assess(cameras, SCREWS[[i, j], :6], HOLD_HEAD, target),
            tips=assess(cameras, [m[VIEWS[t]] for t in (i, j)], m["head"], target),
        )
        print(
            pair["pair"],
            [
                np.round(pair[k]["head_error_px"], 2)
                for k in ("knots", "screws", "tips")
            ],
        )
        out["pairs"].append(pair)
    save(ROOT / "markerless_results.json", out)


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        run()
