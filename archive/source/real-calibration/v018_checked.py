"""Static 65 only. Test a two-sight wrist rotation candidate, never issue commands."""

from v014_validate import (
    raw_burst,
    read,
    ROOT,
    build,
    SN,
    cloud,
    design,
    plank,
    rgb,
    X,
    Y,
    save,
    digest,
    pix,
)
from tower_perception import Wrist
from datasets import rays_from_pixels
from scipy.spatial.transform import Rotation
import cv2, numpy as np, sys, zipfile, tempfile, hashlib, json
from pathlib import Path

SIDES = ("left", "right")
A = "desk65_f0cac68639ed"
B = "desk65_7e33ae71ffef"
C = "desk65_f419e560c73c"
P = ROOT.parents[1] / ".tmp/height65_dec19"


def out(k):
    return ROOT / ("v018_" + k)


def witness(im, side):
    # Outward upper contour support on an exposed plank, not a surveyed corner.
    v = im[:, :, 2].astype(float) - im[:, :, 0]
    if side == "right":
        v = v[:, ::-1].copy()
    supports = []
    for th in [15, 19, 23]:
        n, labels, stats, _ = cv2.connectedComponentsWithStats(
            (v >= th).astype("uint8")
        )
        matches = []
        for k, (x, y, w, h, count) in enumerate(stats[1:], 1):
            if count < 600 or y < 265 or x < 440 or x + w > 639 or w < 33:
                continue
            iy, ix = np.where(labels == k)
            z = ix - 1.55 * iy
            ii = z >= z.max() - 2
            u = np.median(ix[ii])
            matches.append([u if side == "left" else 639 - u, np.median(iy[ii])])
        if len(matches) != 1:
            return None
        supports.append(matches[0])
    if np.max(np.ptp(supports, axis=0)) > 6:
        return None
    return np.median(supports, axis=0)


def norm(x):
    return x / np.linalg.norm(x, axis=-1, keepdims=True)


def proj(cam, vec):
    if np.min(vec[:, 2]) <= 0:
        raise ValueError("behind")
    return cv2.fisheye.projectPoints(
        vec.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), cam.k, cam.dist
    )[0][:, 0]


def session(folder):
    rows, meta = raw_burst(folder)
    m = read(folder / "map.npz")
    for k, v in build(SN, [r[:3] for r in rows]).items():
        np.testing.assert_equal(m[k], v)
    samples = []
    for t, d, j, f in rows:
        obj = plank(rgb(f["head"]), j, m["plane"])
        if obj is None:
            continue
        a = obj["axis"]
        basis = np.array([a, a[::-1] * [1, -1]])
        c = obj["center_xy_mm"]
        q = cloud(d, j)
        e = (q[:, :2] - c) @ basis.T
        inside = (abs(e[:, 0]) < obj["length_mm"] / 2 - 10) & (
            abs(e[:, 1]) < obj["width_mm"] / 2 - 8
        )
        h = q[:, 2] - design(q) @ m["plane"]
        use = inside & (q[:, 2] > 450) & (q[:, 2] < 1450)
        if use.sum() < 100 or np.mean(abs(h[use] - 20) < 12) < 0.7:
            continue
        H = np.median(h[use])
        vals = []
        for s in [1, -1]:
            sel = use & (e[:, 0] * s > 105)
            vals.append(
                np.percentile(h[sel], [10, 50, 90]) if sel.sum() >= 20 else None
            )
        corners = obj["corners_xy_mm"]
        xyz = np.c_[corners, design(corners) @ m["plane"] + H]
        views = {}
        rejected = {}
        for side, ix in zip(SIDES, [1, 0]):
            im = rgb(f[side])
            cam = Wrist((im, j), side)
            pt = witness(im, side)
            rays = norm((xyz * 0.001 - cam.eye) @ cam.rot)
            if pt is None:
                rejected[side] = "contour_missing_or_clipped"
                continue
            try:
                ray = checked_ray(cam, pt)
            except ValueError:
                rejected[side] = "outside_projection_domain"
                continue
            views[side] = dict(
                ray=rays[ix],
                obs=ray,
                uv=pt,
                nominal=proj(cam, rays)[ix],
                all_rays=rays,
            )
        samples.append(
            dict(
                stamp=t,
                xy=c,
                axis=a,
                yaw=obj["yaw_deg"],
                dims=[obj["length_mm"], obj["width_mm"]],
                height=H,
                ends=vals,
                raw_median=np.median(h[inside]),
                excluded=int((inside & ~use).sum()),
                raw_n=int(inside.sum()),
                views=views,
                rejected=rejected,
                corners=corners,
            )
        )
    if not samples:
        raise ValueError("no unique plank with credible depth")
    xy = np.median([r["xy"] for r in samples], 0)
    axis = norm(np.median([r["axis"] for r in samples], 0))
    off = np.stack([X - xy[0], Y - xy[1]], -1)
    box = (abs(off @ axis) < 188) & (abs(off @ (axis[::-1] * [1, -1])) < 33)
    return (
        dict(
            meta=meta,
            samples=samples,
            xy=xy,
            axis=axis,
            counts=np.bincount(m["status"][box], minlength=6),
            plane=m["plane"],
        ),
        rows,
    )


def checked_ray(cam, pt):
    ray = rays_from_pixels(np.array(pt, float)[None], cam.k, cam.dist, True)[0]
    theta = np.arctan(np.linalg.norm(ray[:2]))
    angles = np.linspace(0, theta, 256)
    der = 1 + sum(
        (2 * i + 3) * d * angles ** (2 * i + 2)
        for i, d in enumerate(np.ravel(cam.dist))
    )
    if np.min(der) <= 0 or np.linalg.norm(proj(cam, ray[None])[0] - pt) > 0.1:
        raise ValueError("ambiguous inverse or roundtrip")
    return norm(ray)


def fit(train):
    result = {}
    for side in SIDES:
        z = []
        for a in train:
            v = [s["views"][side] for s in a["samples"] if side in s["views"]]
            if not v:
                break
            z.append([norm(np.median([r[k] for r in v], 0)) for k in ["obs", "ray"]])
        if len(z) != len(train):
            continue
        a, b = np.array(z).transpose(1, 0, 2)
        angle = np.degrees(np.arccos(np.clip(b[0] @ b[1], -1, 1)))
        if angle < 8:
            continue
        rot, loss = Rotation.align_vectors(a, b)
        result[side] = dict(matrix=rot.as_matrix(), angle=angle, fit_loss=loss)
    return result


def assess(data, rows, model):
    for s in data["samples"]:
        t, d, j, f = next(r for r in rows if r[0] == s["stamp"])
        for side, v in s["views"].items():
            if side not in model:
                continue
            cam = Wrist((rgb(f[side]), j), side)
            r = Rotation.from_matrix(model[side]["matrix"])
            v["adjusted"] = proj(cam, r.apply(v["ray"][None]))[0]
            v["errors"] = [
                np.linalg.norm(v[k] - v["uv"]) for k in ["nominal", "adjusted"]
            ]
    data["reliable_grip"] = False
    data["n_valid"] = len(rows)
    data["height_mm"] = np.median([s["height"] for s in data["samples"]])
    data["end_heights_mm"] = [
        (
            np.median(
                [s["ends"][i][1] for s in data["samples"] if s["ends"][i] is not None]
            )
            if any(s["ends"][i] is not None for s in data["samples"])
            else None
        )
        for i in range(2)
    ]
    data["xy_range_mm"] = np.ptp([s["xy"] for s in data["samples"]], 0)


def check(root, names):
    frozen = out("diagnostic.json")
    if "--fit" in sys.argv:
        assert not frozen.exists()
        model = fit([session(root / n)[0] for n in (A, B)])
        save(
            frozen,
            dict(
                model=model,
                train=[A, B],
                diagnostic_limit_px=5,
                control=False,
                code=digest(Path(__file__)),
            ),
        )
        return
    model = json.loads(frozen.read_bytes())
    assert digest(Path(__file__)) == model["code"]
    for k, name in zip("ABCD", names):
        data, rows = session(root / name)
        assess(data, rows, model["model"])
        save(out("check_" + k + ".json"), data)
        print(
            k,
            data["xy"],
            data["counts"],
            data["end_heights_mm"],
            len(rows),
            len(data["samples"]),
        )
        for side in SIDES:
            v = [
                s["views"][side]
                for s in data["samples"]
                if "errors" in s["views"].get(side, {})
            ]
            print(
                side,
                len(v),
                (
                    np.median([r["errors"] for r in v], 0)
                    if v
                    else data["samples"][-1]["rejected"].get(side)
                ),
            )


if __name__ == "__main__":
    if out("frames.zip").exists():
        with tempfile.TemporaryDirectory() as tmp, zipfile.ZipFile(
            out("frames.zip")
        ) as z:
            z.extractall(tmp)
            check(Path(tmp), json.loads(z.read("names.json")))
    else:
        check(P, [A, B, C] + sys.argv[1:])
