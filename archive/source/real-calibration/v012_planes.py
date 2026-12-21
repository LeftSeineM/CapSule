"""Offline only. Run from workspace root with D:/Anaconda/python.exe -B 成果展示/PROVE机器人自主标定/v012_planes.py"""

from datasets import *
from tower_clearance import arm_models, geometry
from v004_local import profile
from v004_height import design
from scipy.spatial import Delaunay
from scipy.optimize import least_squares
from itertools import product
import csv

SN = "CONFIGURE_DEVICE_SERIAL"
sides = ["left", "right"]


def plane(X, y):
    return np.linalg.lstsq(X, y, rcond=None)[0]


def stats(e):
    e = np.asarray(e)
    return dict(
        n=len(e),
        signed_median=np.median(e),
        mae=np.mean(abs(e)),
        rmse=np.mean(e**2) ** 0.5,
        p50=np.median(abs(e)),
        p95=np.percentile(abs(e), 95),
        max_abs=max(abs(e)),
    )


def pose(j):
    link = "camera_head_front_depth_optical_frame"
    A = np.eye(4)
    while link != "chassis_base_link":
        k, v = next(
            (k, v)
            for k, v in geometry.joints.items()
            if v.find("child").get("link") == link
        )
        o = v.find("origin")
        F = geometry.mat(
            Rotation.from_euler("xyz", geometry.xyz(o, "rpy")).as_matrix(),
            geometry.xyz(o, "xyz"),
        )
        if k in ("head_yaw_joint", "head_pitch_joint", "lift_joint"):
            axis = geometry.xyz(v.find("axis"), "xyz")
            if k == "lift_joint":
                F[:3, 3] += j[k] * axis
            else:
                F[:3, :3] = F[:3, :3] @ Rotation.from_rotvec(j[k] * axis).as_matrix()
        A = F @ A
        link = v.find("parent").get("link")
    return A


def points(d, j):
    A = pose(j)
    K = np.reshape(CAL["depth_K"], (3, 3))
    v, u = np.nonzero(d)
    rays = np.c_[(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(len(v))]
    return (rays * d[v, u, None]) @ A[:3, :3].T + 1000 * A[:3, 3]


def fit_table(q, maskxy):
    # broad workspace / height range, no forced fit to previous plane
    q = q[
        (q[:, 0] > 360)
        & (q[:, 0] < 900)
        & (abs(q[:, 1]) < 480)
        & (q[:, 2] > 660)
        & (q[:, 2] < 860)
    ]
    for xy in maskxy:
        q = q[np.sum((q[:, :2] - xy) ** 2, axis=1) > 60**2]
    bins = np.arange(658, 863, 2)
    h, _ = np.histogram(q[:, 2], bins)
    z0 = bins[np.argmax(np.convolve(h, [1, 1, 1, 1, 1], mode="same"))] + 1
    cells = ((q[:, 0] - 360) // 45).astype(int) * 100 + ((q[:, 1] + 480) // 45).astype(
        int
    )
    perm = np.argsort(cells)
    parts = np.split(perm, np.flatnonzero(np.diff(cells[perm])) + 1)
    tiles = []
    for idx in parts:
        if len(idx) < 35:
            continue
        w = q[idx]
        v = np.median(w, axis=0)
        if np.median(abs(w[:, 2] - v[2])) < 4:
            tiles.append(v)
    tiles = np.array(tiles)
    X = design(tiles)
    y = tiles[:, 2]
    c = np.array([0, 0, z0])
    for gate in (12, 7, 5, 4, 4):
        good = abs(y - X @ c) < gate
        if good.sum() < 35 or np.linalg.cond(X[good]) > 12:
            raise ValueError("insufficient table coverage")
        c = plane(X[good], y[good])
    return c, tiles[good], len(y), np.percentile(abs((y - X @ c)[good]), 95)


def mesh_min(arm, q, grip, coeff):
    _, links = arm.fk(q, grip)
    verts = (
        np.vstack(
            [
                geometry.pt(links[k], v)
                for k, v in arm.mesh.items()
                if "gripper_" in k and "base" not in k
            ]
        )
        * 1000
    )
    z = verts[:, 2] - design(verts) @ coeff
    return verts[z.argmin()]


def load_points():
    arms = arm_models()
    pairs = [load(ROOT / f"v011_pair{i:02}.json") for i in range(1, 8)]
    xy = np.array([pair[s]["tcp_mm"][:2] for pair in pairs for s in sides])
    old = np.array(profile()["slopes_mm_per_100_and_intercept"])
    refs = []
    obs = []
    rows = []
    tilesets = []
    for i, pair in enumerate(pairs, 1):
        tag = pair["tag"]
        f = ROOT / (tag + "_raw.zip")
        assert f.stem == f"v011_pair{i:02}_raw" and pair["serial"] == SN
        with zipfile.ZipFile(f) as z:
            assert z.testzip() is None and load(ROOT / (tag + ".json")) == json.loads(
                z.read(tag + ".json")
            )
            raw = [json.loads(z.read(str(j) + ".json")) for j in range(3)]
            for j, a in enumerate(raw):
                assert a["sn"] == SN and set(a["frames"]) == {
                    "head",
                    "depth",
                    "left",
                    "right",
                }
                assert all(
                    hashlib.sha256(z.read(n)).hexdigest() == sha
                    for ts, n, sha in a["frames"].values()
                )
                skew = 1000 * np.ptp([v[0] for v in a["frames"].values()])
                assert skew <= 150
                joints = {k: (v + a["q1"][1][k]) / 2 for k, v in a["q0"][1].items()}
                assert abs(joints["lift_joint"] - 0.5) < 0.001
                d = decode_depth(z.read(a["frames"]["depth"][1]))
                c, tiles, n, p95 = fit_table(points(d, joints), xy)
                refs.append(
                    dict(
                        group=i,
                        frame=j,
                        skew_ms=skew,
                        pitch=joints["head_pitch_joint"],
                        yaw=joints["head_yaw_joint"],
                        lift=joints["lift_joint"],
                        plane=c,
                        n_used=len(tiles),
                        n_tiles=n,
                        p95_inlier=p95,
                    )
                )
                tilesets.append(tiles)
            obs.append(
                dict(
                    group=i,
                    file=f.name,
                    sha256=digest(f),
                    all_contact_by_user=True,
                    contact_timing="stationary pose only",
                    grade="user-confirmed table touch, unknown compression",
                )
            )
        for k, side in enumerate(sides):
            v = pair[side]
            q = np.array(v["q"])
            qraw = np.array(
                [
                    [a[m][1][f"{side}_arm_joint{l}"] for l in range(1, 7)]
                    for a in raw
                    for m in ["q0", "q1"]
                ]
            )
            assert np.max(np.ptp(qraw, axis=0)) < 0.005 and np.allclose(
                np.median(qraw, axis=0), q
            )
            p, r = fk(k, q)
            p = p * 1000
            assert np.linalg.norm(p - v["tcp_mm"]) < 0.001
            m = mesh_min(arms[k], q, v["grip"], old)
            rows.append(
                dict(
                    group=i,
                    arm=side,
                    xyz=p,
                    lowest=m,
                    tool_z_row=r[2],
                    tilt_deg=np.degrees(np.arccos(-r[2, 0])),
                    wrench=np.median(v["wrench"], axis=0),
                    span_rad=v["span_rad"],
                    grip=v["grip"],
                    q=q,
                )
            )
    return rows, refs, obs, tilesets, old


def evaluate():
    rows, refs, obs, tilesets, old = load_points()
    pts = np.array([v["xyz"] for v in rows])
    m = np.array([v["lowest"] for v in rows])
    X = design(pts)
    y = pts[:, 2]
    groups = np.repeat(np.arange(1, 8), 2)
    arm = np.tile([1, -1], 7)
    g = np.array(
        [
            np.median([r["plane"] for r in refs if r["group"] == i], 0)
            for i in range(1, 8)
        ]
    )
    depth = np.median(g, axis=0)
    base = X @ depth
    gap = y - base
    tipgap = m[:, 2] - design(m) @ depth
    naive = plane(X, y)
    # Withhold both sides of each pose from the plane and correction estimate.
    cot = np.array([v["tool_z_row"] for v in rows])
    cos = 1 + cot[:, 0]
    reach = (pts[:, 0] - 600) / 100
    rad = (np.hypot(m[:, 0] - 192, m[:, 1] - 266 * arm) - 400) / 100
    q = np.array([a["q"] for a in rows])
    lever = (
        (m[:, 0] - 192) * np.cos(q[:, 0])
        + (m[:, 1] - 266 * arm) * np.sin(q[:, 0])
        - 25
        - 400
    ) / 100
    models = {
        "radial_arm": np.c_[np.ones(14), rad, arm],
        "lever_arm": np.c_[np.ones(14), lever, arm],
        "lever_tilt_arm": np.c_[np.ones(14), lever, cos, arm],
        "raw_touch_plane": X,
        "fixed_offset": np.ones((14, 1)),
        "arm_offset": np.c_[np.ones(14), arm],
        "tilt": np.c_[np.ones(14), cos],
        "reach": np.c_[np.ones(14), reach],
        "tilt_reach": np.c_[np.ones(14), cos, reach],
        "tilt_reach_arm": np.c_[np.ones(14), cos, reach, arm],
        "arm_frame_TCP": cot,
    }
    arms = arm_models()

    def finger_z(ix, angles):
        v = mesh_min(arms[ix % 2], angles, rows[ix]["grip"], old)
        return v[2] - (design(v[None]) @ old)[0]

    jac = np.array(
        [
            [
                (finger_z(i, v + d) - finger_z(i, v - d)) / 0.0002
                for d in np.eye(6) * 0.0001
            ]
            for i, v in enumerate(q)
        ]
    )
    reg = {"J2": [1], "J23": [1, 2], "J234": [1, 2, 3], "J23456": [1, 2, 3, 4, 5]}

    def ridge(a, y):
        return np.linalg.solve(a.T @ a + np.eye(a.shape[1]), a.T @ y)

    def mat(axes):
        return np.c_[np.ones(14) * 8, arm * 5, jac[:, axes] * 0.01]

    errors = {k: np.zeros(14) for k in models}
    errors.update(
        {
            k: np.zeros(14)
            for k in ["tcp", "finger_geometry", "depth_vs_old", "depth_repeat"]
        }
    )
    for k in reg:
        errors[k] = np.zeros(14)
    for i in range(1, 8):
        test = groups == i
        train = ~test
        ref = np.median(g[np.arange(1, 8) != i], axis=0)
        yy = m[:, 2] - design(m) @ ref
        errors["tcp"][test] = (y - X @ ref)[test]
        errors["finger_geometry"][test] = yy[test]
        errors["depth_vs_old"][test] = X[test] @ (g[i - 1] - old)
        errors["depth_repeat"][test] = X[test] @ (g[i - 1] - ref)
        for k, axes in reg.items():
            A = mat(axes)
            errors[k][test] = yy[test] - A[test] @ ridge(A[train], yy[train])
        for key, A in models.items():
            label = y if key == "raw_touch_plane" else yy
            errors[key][test] = label[test] - A[test] @ plane(A[train], label[train])
    scores = {
        k: dict(
            stats(v),
            le5=int((abs(v) <= 5).sum()),
            by_side={side: stats(v[j::2]) for j, side in enumerate(sides)},
            min_signed=v.min(),
            max_signed=v.max(),
        )
        for k, v in errors.items()
    }
    hull = Delaunay(np.vstack(tilesets)[:, :2])
    for idx, r in enumerate(rows):
        r.update(
            arm_reach_mm=rad[idx] * 100 + 400,
            lever_mm=lever[idx] * 100 + 400,
            depth_z_mm=base[idx],
            frozen_z_mm=X[idx] @ old,
            tcp_above_mm=gap[idx],
            finger_above_mm=tipgap[idx],
            raw_plane_residual_mm=y[idx] - X[idx] @ naive,
            in_hull=bool(hull.find_simplex(pts[idx, :2]) >= 0),
            heldout={k: e[idx] for k, e in errors.items()},
        )
    result = dict(
        sn=SN,
        deploy=False,
        independent_absolute_height_mm=None,
        depth_frames=refs,
        depth_by_pair=g,
        depth_plane=depth,
        old_plane=old,
        touch_plane=naive,
        mesh_plane=plane(design(m), m[:, 2]),
        fit_stats=stats(y - X @ naive),
        geometry_gap_stats=stats(tipgap),
        tcp_gap_stats=stats(gap),
        scores=scores,
        points=rows,
        coefficients={
            k: plane(v, y if k == "raw_touch_plane" else tipgap)
            for k, v in models.items()
        },
        prior_annotation=obs,
        exploratory_jacobian_mm_per_rad=jac,
        shrinkage={k: ridge(mat(a), tipgap) for k, a in reg.items()},
    )
    result["normal_angle_deg"] = np.degrees(
        np.arccos(
            np.clip(
                np.dot(np.r_[-depth[:2] / 100, 1], np.r_[-naive[:2] / 100, 1])
                / (
                    np.linalg.norm(np.r_[-depth[:2] / 100, 1])
                    * np.linalg.norm(np.r_[-naive[:2] / 100, 1])
                ),
                -1,
                1,
            )
        )
    )
    result["region_stats"] = {
        label: {
            k: stats(errors[k][cond])
            for k in ["finger_geometry", "J23", "lever_tilt_arm", "raw_touch_plane"]
        }
        for label, cond in [("central", groups >= 4), ("peripheral", groups < 4)]
    }
    result["plane_side"] = {s: plane(X[j::2], y[j::2]) for j, s in enumerate(sides)}
    print("depth by set", g.round(3))
    print("depth old touch low", np.round([depth, old, naive, result["mesh_plane"]], 3))
    print("fit", result["fit_stats"])
    print("raw/low error", np.c_[gap, tipgap].round(2).T)
    for k, v in scores.items():
        print(k, np.round([v["mae"], v["p50"], v["p95"], v["max_abs"]], 2))
    print("hull", [v["in_hull"] for v in rows])
    save(ROOT / "v012_planes.json", result)


if __name__ == "__main__":
    evaluate()
