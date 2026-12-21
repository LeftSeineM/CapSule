"""Offline height study. No actuator or transport, no permitted contact output."""

from datasets import *
from tower_perception import depth_geometry
import re

ARCHIVES = [
    ("white65.zip", ""),
    ("v002_samples.zip", "precheck/"),
    ("v003_originals.zip", "v003_pre/"),
    ("v003_originals.zip", "v003_static/"),
]
SERIAL = "CONFIGURE_DEVICE_SERIAL"
KEYS = ["post_3", "post_4", "long_5", "short_6"]


def design(x):
    return np.c_[(x[:, :2] - [600, 0]) / 100, np.ones(len(x))]


def fit(x):
    a = design(x)
    keep = np.ones(len(a), bool)
    for _ in range(5):
        if keep.sum() < 12 or np.linalg.cond(a[keep]) > 12:
            raise ValueError("insufficient support")
        p = np.linalg.lstsq(a[keep], x[keep, 2], rcond=None)[0]
        keep = abs(a @ p - x[:, 2]) < 4
    return p


def extract(depth, scene):
    g = depth_geometry(depth)
    xyz = g.origin + g.rays * depth[:, :, None]
    pts = xyz[
        (depth > 0)
        & (xyz[:, :, 0] > 360)
        & (xyz[:, :, 0] < 840)
        & (abs(xyz[:, :, 1]) < 300)
        & (abs(xyz[:, :, 2] - 753) < 65)
    ]
    free = np.ones(len(pts), bool)
    surfaces = {}
    for k, obj in scene.items():
        a = np.array(obj["axis"])
        xy = pts[:, :2] - 1000 * np.array(obj["center"])
        edge = abs(xy @ np.array([a, [-a[1], a[0]]]).T) - 500 * np.array(
            obj["dims"][:2]
        )
        free &= edge.max(1) > 20
        if k in KEYS:
            surfaces[k] = pts[edge.max(1) < -9]
    tiles = []
    ids = []
    for i in range(8):
        for j in range(10):
            q = pts[
                free & ((pts[:, 0] - 360) // 60 == i) & ((pts[:, 1] + 300) // 60 == j)
            ]
            if len(q) < 45:
                continue
            mid = np.median(q, axis=0)
            if np.median(abs(q[:, 2] - mid[2])) > 3 or abs(mid[2] - 753) > 20:
                continue
            tiles.append(mid)
            ids.append([i, j])
    return np.array(tiles), np.array(ids), surfaces


def samples():
    for file, folder in ARCHIVES:
        with zipfile.ZipFile(ROOT / file) as z:
            r = json.loads(z.read(folder + "records.json"))["records"]
            if r[0].get("serial") != SERIAL:
                raise ValueError("serial")
            d = r[1]["recording"]["diagnostics"]
            diag = {
                k: float(
                    re.search(r"force=Vector3.*?z=([-+0-9.eE]+)", d[k + "_wrench"])[1]
                )
                for k in ["left", "right"]
            }
            for i, row in enumerate(r):
                if "depth" not in row.get("frames", {}):
                    continue
                m = row["frames"]["depth"]
                raw = z.read(folder + m["file"])
                if hashlib.sha256(raw).hexdigest() != m["sha256"]:
                    raise ValueError("depth hash")
                yield folder or "white", i, row["state"], diag, m, decode_depth(raw)


def evaluate():
    scene = load(ROOT / "v002_instances.json")["scene"]
    rows = []
    groups = {}
    for session, i, state, wrench, m, d in samples():
        tiles, ids, objects = extract(d, scene)
        if (
            abs(state["lift_m"] - 0.5) > 0.001
            or abs(state["head_pitch_rad"] - 0.17871) > 0.003
            or abs(state["head_yaw_rad"]) > 0.005
        ):
            raise ValueError("outside pose")
        split = (ids.sum(1) % 2) == 0
        train = tiles[split]
        test = tiles[~split]
        if not rows:
            model = fit(train)
            base = np.median(train[:, 2])
            ref = state
        if session not in groups:
            groups[session] = dict(
                first_wrench_raw=wrench,
                first_state=state,
                max_q_difference_from_first_rad=np.max(
                    abs(np.array(state["q"]) - ref["q"])
                ),
                indices=[],
            )
        groups[session]["indices"].append(i)
        residuals = {
            k: test[:, 2] - v
            for k, v in dict(
                flat=base, frozen=design(test) @ model, local=design(test) @ fit(train)
            ).items()
        }
        obj = {}
        for k, q in objects.items():
            nominal = scene[k]["dims"][2] * 1000
            if len(q) < 30:
                obj[k] = None
                continue
            h = q[:, 2] - design(q) @ model
            obj[k] = dict(
                n=len(q),
                height_mm=np.median(h),
                spread_mad_mm=np.median(abs(h - np.median(h))),
                nominal_mm=nominal,
                delta_mm=np.median(h) - nominal,
            )
        rows.append(
            dict(
                session=session,
                index=i,
                stamp=m["stamp_s"],
                sha=m["sha256"],
                train_count=len(train),
                test_tiles=ids[~split],
                test_xyz_mm=test,
                residual_mm=residuals,
                objects=obj,
            )
        )
    return dict(
        physical_release=False,
        contact_permitted=False,
        absolute_tip_error_mm=None,
        force_units=None,
        serial=SERIAL,
        archives={name: digest(ROOT / name) for name, _ in ARCHIVES},
        model=dict(
            origin_xy_mm=[600, 0],
            slopes_mm_per_100_and_intercept=model,
            flat_mm=base,
            train=rows[0]["sha"],
        ),
        sessions=groups,
        frames=rows,
    )


def summary(r):
    for key, s in r["sessions"].items():
        rows = [a for a in r["frames"] if a["session"] == key]
        p95 = {
            k: round(
                float(
                    np.percentile(
                        abs(np.concatenate([a["residual_mm"][k] for a in rows])), 95
                    )
                ),
                3,
            )
            for k in ["flat", "frozen", "local"]
        }
        h = {
            k: np.round(
                np.median(
                    [a["objects"][k]["height_mm"] for a in rows if a["objects"][k]]
                ),
                2,
            )
            for k in KEYS
        }
        print(
            key,
            len(rows),
            p95,
            h,
            s["first_wrench_raw"],
            round(s["max_q_difference_from_first_rad"], 4),
        )
    print(r["model"])


if __name__ == "__main__":
    r = evaluate()
    summary(r)
    save(ROOT / "v004_height.json", r)
