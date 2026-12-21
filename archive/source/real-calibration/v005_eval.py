"""Offline 65. Feature windows manually identified on the archived scene; no motion."""

from datasets import *
from v004_eval import frozen, project
from v004_local import profile
from v004_height import design, extract
from v003_audit import profile as old
from v002_eval import components, projected_reference
from v002_plan import burst, vertices, initial_scene
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from pathlib import Path

S = W / ".tmp/height65_dec19"
L = S / "v005_live"
TAGS = ["fixed", "fresh", "left01", "still", "returncheck", "homepre", "home"]


def spot(im, uv, rad, contrast):
    x, y = uv
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY).astype("f")
    low = cv2.GaussianBlur(g, (3, 3), 0.6)
    diff = cv2.GaussianBlur(g, (21, 21), 4) - low
    a = diff[y - rad : y + rad + 1, x - rad : x + rad + 1]
    i, j = np.unravel_index(a.argmax(), a.shape)
    if a[i, j] < contrast or min(i, j, 2 * rad - i, 2 * rad - j) < 1:
        return None
    return np.array([x + j - rad, y + i - rad], float)


def getmarks(im, side):
    if side == "right":
        return dict(knot=spot(im, (45, 388), 6, 9), screw=spot(im, (120, 292), 4, 13))
    # One common search area for both views. Locate the table hole first.
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    n, ids, stats, ct = cv2.connectedComponentsWithStats((g < 145).astype("uint8"))
    opts = [
        i
        for i in range(1, n)
        if 590 < ct[i, 0] < 627 and 290 < ct[i, 1] < 330 and 24 < stats[i, 4] < 180
    ]
    if len(opts) != 1:
        return dict(hole=None, knotA=None, knotB=None)
    h = ct[opts[0]]
    a, b = np.rint(h).astype(int)
    return dict(
        hole=h,
        knotA=spot(im, (a - 6, b + 89), 7, 8),
        knotB=spot(im, (a + 1, b + 112), 7, 10),
    )


def anchor(im, side):
    ids, stats, centers, allowed = components(im)
    ok = [
        j
        for j, (x, y) in enumerate(centers)
        if 340 < stats[j, 4] < 700
        and (
            (side == "left" and 540 < x < 590 and 290 < y < 345)
            or (side == "right" and 70 < x < 110 and 270 < y < 320)
        )
    ]
    if len(ok) != 1:
        raise ValueError(("anchor identity", ok))
    return centers[ok[0]]


def centroid(cam, obj, model):
    pts = project(cam, vertices(obj), model)
    hull = pts[cv2.convexHull(pts.astype("f"), returnPoints=False).ravel()]
    nxt = np.roll(hull, -1, axis=0)
    areas = hull[:, 0] * nxt[:, 1] - hull[:, 1] * nxt[:, 0]
    return ((hull + nxt) * areas[:, None]).sum(0) / (3 * areas.sum())


def registration(cam, obj, uv, model):
    xy = centroid(cam, obj, model)
    a, b = rays_from_pixels(np.array([uv, xy]), *model, True)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    v = np.cross(a, b)
    return (
        v * np.arctan2(np.linalg.norm(v), np.dot(a, b)) / max(1e-15, np.linalg.norm(v))
    )


def inverse(uv, model):
    if uv is None:
        return None
    try:
        x = rays_from_pixels(uv[None], *model, True)[0]
        v = np.arctan2(np.linalg.norm(x[:2]), x[2])
        return float(v) if np.isfinite(v) and v <= 1.27 else None
    except ValueError:
        return None


def near_anchor(im, side):
    # Manual, fixed scene windows from training burst only. The left cap touches the post in the mask.
    x, y, w, h = (597, 340, 43, 44) if side == "left" else (14, 313, 43, 44)
    b, g, r = im[y : y + h, x : x + w].astype(float).transpose(2, 0, 1)
    rows, cols = np.nonzero((r - b > 17) & (r > 115) & (g > b))
    if len(cols) < 300:
        raise ValueError("near anchor missing")
    return np.array([x + cols.mean(), y + rows.mean()])


def double_reg(seq, side, sc, m):
    keys = ("post_0", "post_3") if side == "left" else ("post_1", "post_4")
    samples = []
    for a, b in seq:
        im = rgb(b[side])
        uv = [anchor(im, side), near_anchor(im, side)]
        samples.append((wrist(a["state"]["positions"], side), uv))

    def loss(r):
        return np.r_[
            np.concatenate(
                [
                    centroid(cam.updated(np.r_[np.zeros(3), r]), sc[key], m) - obs
                    for cam, uv in samples
                    for key, obs in zip(keys, uv)
                ]
            ),
            r / 0.07,
        ]

    fit = least_squares(
        loss, np.zeros(3), bounds=(-0.15, 0.15), loss="soft_l1", f_scale=3
    )
    if not fit.success:
        raise ValueError("fit")
    return fit.x


def main():
    cv2.setNumThreads(1)
    frames = {k: burst(L / k) for k in TAGS}
    x, f = frames["fixed"][1]
    sc = initial_scene(x, f)
    table = profile()
    p = table["slopes_mm_per_100_and_intercept"]
    H = rgb(f["head"])
    targets = {
        "left": dict(
            hole=np.array([1036.0, 334.0]),
            knotA=spot(H, (796, 516), 6, 12),
            knotB=spot(H, (787, 562), 6, 12),
        ),
        "right": dict(knot=spot(H, (462, 546), 6, 9), screw=spot(H, (436, 304), 5, 14)),
    }
    # Establish only a head-relative proxy for scoring. No wrist points used.
    xyz = {}
    for side, d in targets.items():
        xyz[side] = {}
        for name, u in d.items():
            if u is None:
                raise ValueError(name)
            pt = projected_reference(u, 0.753)
            z = (design(pt[None] * 1000) @ p)[0] / 1000 + (
                0.020 if name.startswith("knot") else 0
            )
            xyz[side][name] = projected_reference(u, z)
    print("head", targets)
    candidate = frozen()
    rot = {}
    two = {}
    rows = []
    zrows = []
    for side, k in [("left", "post_0"), ("right", "post_1")]:
        reg = [
            registration(
                wrist(a["state"]["positions"], side),
                sc[k],
                anchor(rgb(b[side]), side),
                candidate[side],
            )
            for a, b in frames["fixed"]
        ]
        rot[side] = np.median(reg, axis=0)
        two[side] = double_reg(frames["fixed"], side, sc, candidate[side])
    for phase, seq in frames.items():
        for i, (a, b) in enumerate(seq):
            init = a["state"]
            tiles, ids, objs = extract(decode_depth(b["depth"]), sc)
            err = tiles[:, 2] - design(tiles) @ p
            zrows.append(
                dict(
                    tag=phase,
                    i=i,
                    n=len(tiles),
                    p95_mm=np.percentile(abs(err), 95),
                    median_mm=np.median(err),
                    skew_ms=np.ptp([o["stamp_s"] for o in a["frames"].values()]) * 1000,
                    lift_m=init["lift_m"],
                    grips=init["grips"],
                    q=init["q"],
                )
            )
            for side in ["left", "right"]:
                cam = wrist(init["positions"], side)
                m = candidate[side]
                k0 = lens(side)
                obs = getmarks(rgb(b[side]), side)
                for name, uv in obs.items():
                    raw = xyz[side][name][None]
                    out = dict(
                        tag=phase,
                        i=i,
                        side=side,
                        feature=name,
                        uv=uv,
                        factory_theta=inverse(uv, k0),
                        candidate_theta=inverse(uv, m),
                    )
                    for key, pose, model in [
                        ("factory", cam, k0),
                        (
                            "v003",
                            cam.updated(
                                np.r_[
                                    np.zeros(3),
                                    old()["candidate"][side]["orientation_rad"],
                                ]
                            ),
                            k0,
                        ),
                        ("v004", cam, m),
                        ("one_anchor", cam.updated(np.r_[np.zeros(3), rot[side]]), m),
                        ("two_anchors", cam.updated(np.r_[np.zeros(3), two[side]]), m),
                    ]:
                        pred = project(pose, raw, model)[0]
                        out[key] = dict(
                            uv=pred,
                            error=None if uv is None else np.linalg.norm(uv - pred),
                        )
                    rows.append(out)
    for phase in ["fresh", "still", "home"]:
        for side in ["left", "right"]:
            for name in targets[side]:
                a = [
                    v
                    for v in rows
                    if v["tag"] == phase
                    and v["side"] == side
                    and v["feature"] == name
                    and v["uv"] is not None
                ]
                print(
                    phase,
                    side,
                    name,
                    len(a),
                    sum(v["factory_theta"] != None for v in a),
                    sum(v["candidate_theta"] != None for v in a),
                    (
                        np.round(
                            [
                                np.median([v[k]["error"] for v in a])
                                for k in [
                                    "factory",
                                    "v003",
                                    "v004",
                                    "one_anchor",
                                    "two_anchors",
                                ]
                            ],
                            2,
                        )
                        if a
                        else "-"
                    ),
                )
    move = load(L / "left01/report.json")
    reply = move["reply"]
    plan = load(L / "left01_plan.json")["info"]

    def actual(tag):
        q = np.median([v["state"]["q"] for v, f in frames[tag]], axis=0).reshape(2, 6)
        return np.array([fk(i, qi)[0] * 1000 for i, qi in enumerate(q)])

    delta = actual("still") - actual("fresh")
    loop = actual("home") - actual("fresh")
    print(
        "fk",
        delta,
        loop,
        "z P95 range",
        np.percentile([v["p95_mm"] for v in zrows], [0, 50, 100]),
    )
    save(
        ROOT / "v005_results.json",
        dict(
            serial="CONFIGURE_DEVICE_SERIAL",
            session=x["session"],
            scope="diagnostics only",
            absolute_accuracy_mm=None,
            contact=False,
            physical_release=False,
            head_reference_px=targets,
            xyz_proxy_m=xyz,
            rotation_diagnostic_only=rot,
            two_diagnostic_only=two,
            rows=rows,
            table=zrows,
            delta_fk_mm=delta,
            return_fk_mm=loop,
            planned_mm=plan["delta_mm"],
            planning_s=plan["planning_s"],
            reply=reply,
            home=load(L / "home/report.json")["reply"],
            video=load(L / "finish/report.json")["sealed"]["recording"],
        ),
    )


if __name__ == "__main__":
    main()
