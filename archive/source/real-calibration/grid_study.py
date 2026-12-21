"""Fixed-board tests, relative grid PnP and held-out cross-camera measurements."""

from datasets import *
from scipy.optimize import least_squares
from threadpoolctl import threadpool_limits
from itertools import combinations

PITCH = 0.0234
grid = np.c_[(np.mgrid[:9, :6].T.reshape(-1, 2) - [4, 2.5]) * PITCH, np.zeros(54)]
fitmask = np.arange(54) % 2 == 0


def matrix(p):
    t = np.eye(4)
    t[:3, :3] = p.R
    t[:3, 3] = p.origin
    return t


def optical(obs, mask=fitmask):
    xy = np.ascontiguousarray(obs[mask, :2])
    good, r, t = cv2.solvePnP(
        grid[mask], xy, np.eye(3), None, flags=cv2.SOLVEPNP_ITERATIVE
    )
    if not good:
        raise ValueError("pose")
    rot = Rotation.from_rotvec(r.ravel()).as_matrix().T
    return Pose(-rot @ t.ravel(), rot)


def transform(t, cam):
    return Pose(t[:3, :3] @ cam.origin + t[:3, 3], t[:3, :3] @ cam.R)


def pixels(cam, obs, side):
    return native_pixels(cam, cam.origin + obs @ cam.R.T, side)


def collect():
    out = []
    for x in load(T / "65_棋盘共视角点.json"):
        rays = {k: np.array(a, float) for k, a in x["views"].items()}
        hp = optical(rays["head"])
        wh = matrix(head) @ np.linalg.inv(matrix(hp))
        row = dict(id=x["source"], hp=hp, head=rays["head"], grid=wh, arms={})
        for s in ["left", "right"]:
            if s not in rays:
                continue
            old = wrist(x["joints"], s)
            obs = rays[s]
            # Choose only the 180-degree ordering; use train points alone.
            prior = old.project(grid[fitmask] @ wh[:3, :3].T + wh[:3, 3])
            rev = np.linalg.norm(obs[::-1][fitmask, :2] - prior) < np.linalg.norm(
                obs[fitmask, :2] - prior
            )
            obs = obs[::-1].copy() if rev else obs
            pose = optical(obs)
            row["arms"][s] = dict(
                prior=old,
                camera=pose,
                obs=obs,
                reverse=bool(rev),
                opt_world=transform(wh, pose),
                joints=x["joints"],
            )
        out.append(row)
    return out


def tri_metrics(rows):
    out = []
    for r in rows:
        if len(r["arms"]) < 2:
            continue
        a, b = [r["arms"][s] for s in ["left", "right"]]
        hp = r["hp"]
        obs_h = r["head"][~fitmask]
        gt = pixels(head, obs_h, "head")
        record = dict(id=r["id"])
        for mode in ("prior", "camera"):
            p, q = a[mode], b[mode]
            mask = ~fitmask
            x, valid, angle, miss = triangulate(
                p, a["obs"][mask], q, b["obs"][mask], min_angle_deg=6, max_miss=0.005
            )
            # Ungated comparison retains high-miss evidence and never controls anything.
            loose, ok, _, _ = triangulate(
                p, a["obs"][mask], q, b["obs"][mask], min_angle_deg=1, max_miss=1
            )
            t = r["grid"]
            if mode == "prior":
                loose = (loose - t[:3, 3]) @ t[:3, :3]

            def head_error(x):
                world = x @ t[:3, :3].T + t[:3, 3]
                return np.linalg.norm(head_pixels(world) - gt, axis=1)

            record[mode] = dict(
                valid=int(valid.sum()),
                test_points=len(x),
                min_angle_deg=angle.min(),
                miss_mm=np.median(miss) * 1000,
                xyz_mm=(
                    np.median(np.linalg.norm(loose - grid[mask], axis=1) * 1000)
                    if ok.all()
                    else None
                ),
                head_px=np.median(head_error(loose)) if ok.all() else None,
            )
        out.append(record)
    return out


def pose_groups(rows, side):
    groups = []
    entries = []
    for r in rows:
        if side not in r["arms"]:
            continue
        a = r["arms"][side]
        p = a["prior"]
        g = next(
            (
                i
                for i, b in enumerate(groups)
                if np.linalg.norm(b.origin - p.origin) < 0.008
                and np.linalg.norm(p.R - b.R) < 0.05
            ),
            len(groups),
        )
        if g == len(groups):
            groups.append(p)
        entries.append(dict(**a, id=r["id"], group=g, worldgrid=r["grid"]))
    return entries


def pack(a):
    return (
        np.array([x["prior"].origin for x in a]),
        np.stack([x["prior"].R for x in a]),
        np.stack([x["worldgrid"] for x in a]),
        np.stack([x["obs"] for x in a]),
    )


def error(d, arrays, mask):
    o, R, G, obs = arrays
    xyz = grid[mask] @ G[:, :3, :3].transpose(0, 2, 1) + G[:, None, :3, 3]
    # d: hand-eye translation, local rotation vector, effective base translation.
    loc = (
        (xyz - o[:, None, :] - d[None, None, 6:9]) @ R - d[:3]
    ) @ Rotation.from_rotvec(d[3:6]).as_matrix()
    return (loc[:, :, :2] / np.maximum(loc[:, :, 2:], 0.01) - obs[:, mask, :2]) * 220


def fit(a):
    arr = pack(a)

    def obj(x):
        return np.r_[error(x, arr, fitmask).ravel(), x * 100.0]

    opt = least_squares(obj, np.zeros(9), loss="soft_l1", f_scale=1, max_nfev=65)
    return opt.x


def evaluate(group, side):
    reps = list({a["group"]: a for a in reversed(group)}.values())[::-1]
    # Keep one per pose and never mix repeated frames in a fold.
    records = []
    for a in reps:
        train = [b for b in reps if b["group"] != a["group"]]
        d = fit(train)
        prior = a["prior"]
        tmp = prior.updated(d)
        transfer = Pose(tmp.origin + d[6:9], tmp.R)
        G = a["worldgrid"]
        xyz = grid[~fitmask] @ G[:3, :3].T + G[:3, 3]
        uv = pixels(prior, a["obs"][~fitmask], side)
        obs_h = a["camera"].plane(a["obs"][~fitmask], [0, 0, 1], [0, 0, 0])
        rec = dict(
            source=a["id"],
            group=a["group"],
            split="whole pose left out",
            params=d,
            grid_reconstruction_mm=np.median(
                np.linalg.norm(obs_h - grid[~fitmask], axis=1)
            )
            * 1000,
        )
        for name, pose in [
            ("factory", prior),
            ("global_loo", transfer),
            ("local", a["opt_world"]),
        ]:
            rec[name] = np.median(
                np.linalg.norm(native_pixels(pose, xyz, side) - uv, axis=1)
            )
        records.append(rec)
    # SVD with common 1 mm / 1 mrad increments, data only, no prior.
    arr = pack(reps)
    d = fit(reps)
    jac = np.stack(
        [
            ((error(d + v, arr, fitmask) - error(d - v, arr, fitmask)) / 2).ravel()
            for v in np.eye(9) * 0.001
        ],
        axis=1,
    )
    sv = np.linalg.svd(jac, compute_uv=False)
    return dict(
        frames=len(group),
        poses=len(reps),
        scaled_singular=sv,
        condition=sv[0] / sv[-1],
        candidate_full_fit=d,
        metrics={
            k: metrics([x[k] for x in records])
            for k in ("factory", "global_loo", "local", "grid_reconstruction_mm")
        },
        folds=records,
    )


def motion(rows, side):
    # Compare distances between camera centers: invariant to choice of grid orientation
    # once the ordering is resolved. Require the board stationary in the head.
    pairs = []
    for a, b in zip(rows, rows[1:]):
        if side not in a["arms"] or side not in b["arms"]:
            continue
        if (
            min(a["id"].count("_"), b["id"].count("_")) < 2
            or a["id"].rsplit("_", 1)[0] != b["id"].rsplit("_", 1)[0]
        ):
            continue
        dh = np.linalg.norm(
            pixels(head, a["head"], "head") - pixels(head, b["head"], "head"), axis=1
        )
        if np.median(dh) > 0.8:
            continue
        x, y = [r["arms"][side] for r in (a, b)]
        d_fk = y["prior"].origin - x["prior"].origin
        d_obs = y["camera"].origin - x["camera"].origin
        mag = lambda v: float(np.linalg.norm(v) * 1000)
        pairs.append(
            dict(
                start=a["id"],
                end=b["id"],
                side=side,
                head_stationary_px=np.median(dh),
                encoder_camera_distance_mm=mag(d_fk),
                optical_camera_distance_mm=mag(d_obs),
                difference_mm=abs(mag(d_fk) - mag(d_obs)),
                is_motion=mag(d_fk) > 4,
            )
        )
    return pairs


def run():
    rows = collect()
    tri = tri_metrics(rows)
    out = dict(pitch_m_assumed=PITCH, three_views=tri, summary={})
    for mode in ["prior", "camera"]:
        out["summary"][mode] = dict(
            valid=sum(x[mode]["valid"] for x in tri),
            total=len(tri) * 27,
            **{
                k: metrics([x[mode][k] for x in tri if x[mode][k] is not None])
                for k in ["head_px", "miss_mm", "xyz_mm"]
            }
        )
        print(
            mode,
            out["summary"][mode]["valid"],
            [
                (
                    k,
                    round(out["summary"][mode][k]["median"], 3),
                    round(out["summary"][mode][k]["p95"], 3),
                )
                for k in ["head_px", "miss_mm", "xyz_mm"]
            ],
        )
    for s in ["left", "right"]:
        arm = evaluate(pose_groups(rows, s), s)
        pairs = motion(rows, s)
        arm["camera_motion"] = pairs
        out[s] = arm
        print(
            s,
            arm["poses"],
            round(arm["condition"], 1),
            [
                (k, round(m["median"], 3), round(m["p95"], 3))
                for k, m in arm["metrics"].items()
            ],
        )
        print(
            "pairs",
            [
                (
                    x["start"][-12:],
                    x["end"][-12:],
                    round(x["encoder_camera_distance_mm"], 1),
                    round(x["optical_camera_distance_mm"], 1),
                )
                for x in pairs
                if x["is_motion"]
            ],
        )
    save(ROOT / "grid_results.json", out)


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        run()
