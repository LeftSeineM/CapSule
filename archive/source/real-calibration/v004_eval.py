"""Offline paired tests only. Never updates the physical camera chain."""

from v004_lens import *
from cross_study import landmarks
from v002_eval import Series
from v003_audit import profile

LOCK = "4d85626cc439035aaf50643f9ac418ab0013e5825ec9e904a2a50d34903de2c6"


def frozen():
    f = ROOT / "v004_candidate.json"
    if digest(f) != LOCK:
        raise ValueError("candidate")
    c = load(f)
    if c["calibration"] != digest(T / "calibration.json") or c["source"] != digest(
        ROOT / "v004_lens.json"
    ):
        raise ValueError("input SHA")
    return {
        s: (np.array(p["calibration_k"]), np.array(p["calibration_d"]))
        for s, p in c["models"].items()
    }


def project(cam, xyz, model):
    x = cam.local(xyz)
    if not np.isfinite(x).all() or np.any(x[:, 2] <= 0):
        raise ValueError("projection")
    return cv2.fisheye.projectPoints(
        np.ascontiguousarray(x.reshape(-1, 1, 3)), np.zeros(3), np.zeros(3), *model
    )[0].reshape(-1, 2)


def optical_test(s, m):
    d = load(ROOT / "v004_lens.json")[s]
    results = []
    for row in d["records"]:
        if row["group"] in d["train"]:
            continue
        if digest(T / row["source"]) != row["sha"]:
            raise ValueError("image")
        im = cv2.cvtColor(rgb((T / row["source"]).read_bytes()), cv2.COLOR_BGR2GRAY)
        ok, pts = cv2.findChessboardCornersSB(
            im, (9, 6), cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
        )
        original = dict(points=np.array(row["points"]), valid=np.array(row["valid"]))
        models = dict(
            factory=lens(s), swapped=lens("right" if s == "left" else "left"), v004=m
        )
        out = dict(
            group=row["group"],
            seeded={k: heldout(original, v) for k, v in models.items()},
            blind=None,
        )
        if ok:
            sample = dict(
                points=pts.reshape(-1, 2).astype(float), valid=np.ones(54, bool)
            )
            out["blind"] = {k: heldout(sample, v) for k, v in models.items()}
        results.append(out)
    return results


def left(m):
    (x, u), (y, v) = landmarks()
    results = []
    for i in range(1, 4):
        row = {"view": i, "quarantine": i == 3}
        for name, model in [("factory", lens("left")), ("v004", m)]:
            rays = rays_from_pixels(u[:, i], *model, True)
            ok, r, t = cv2.solvePnP(
                x, rays[:, :2].copy(), np.eye(3), None, flags=cv2.SOLVEPNP_SQPNP
            )
            if not ok:
                raise ValueError("no PnP")

            def camera(p):
                a = Rotation.from_rotvec(p[:3]).as_matrix().T
                return Pose(-a @ p[3:], a)

            opt = least_squares(
                lambda p: (project(camera(p), x, model) - u[:, i]).ravel(),
                np.r_[r.ravel(), t.ravel()],
                loss="soft_l1",
                f_scale=1.5,
            )
            if not opt.success:
                raise ValueError("pose fit")
            row[name] = np.linalg.norm(
                project(camera(opt.x), y, model) - v[:, i], axis=1
            )
        results.append(row)
    return results


def right(m):
    z = Series()
    d = load(ROOT / "v002_instances.json")
    xyz = np.array([d["reference_xyz_m"][k] for k in ["knot", "hole"]])
    rot = profile()["candidate"]["right"]["orientation_rad"]
    out = []
    for phase in ["fixed", "right_view", "right_check", "before_home", "home"]:
        rows = [a for a in d["rows"] if a["phase"] == phase]
        frames = z.measurements(phase)
        if len(rows) != len(frames):
            raise ValueError("count")
        for i, ((r, f), a) in enumerate(zip(frames, rows)):
            if a["i"] != i or r["session"] != d["new_session"]:
                raise ValueError("record")
            cam = wrist(r["state"]["positions"], "right")
            obs = [a[k]["observed"] for k in ["knot", "hole"]]
            fixed = cam.updated(np.r_[np.zeros(3), rot])
            res = dict(
                phase=phase,
                i=i,
                quarantine=phase not in ("fixed", "home"),
                observed=obs,
            )
            for name, c, k in [
                ("factory", cam, lens("right")),
                ("v003", fixed, lens("right")),
                ("v004", cam, m),
                ("combined", fixed, m),
            ]:
                pred = project(c, xyz, k)
                err = [
                    None if o is None else np.linalg.norm(y - o)
                    for o, y in zip(obs, pred)
                ]
                res[name] = dict(
                    errors_px=err, passed=all(e is not None and e <= 5 for e in err)
                )
            out.append(res)
    z.pack.close()
    return out


def run():
    m = frozen()
    g = {s: optical_test(s, m[s]) for s in m}
    l = left(m["left"])
    r = right(m["right"])
    for s, rows in g.items():
        for test in ["seeded", "blind"]:
            print(
                s,
                test,
                [
                    (k, np.round([a[test][k]["median_px"] for a in rows if a[test]], 3))
                    for k in ["factory", "swapped", "v004"]
                ],
            )
    for a in l:
        print(a["view"], np.round(a["factory"], 2), np.round(a["v004"], 2))
    for a in r:
        if a["i"] == 0:
            print(
                a["phase"],
                [
                    np.round(np.array(a[n]["errors_px"], float), 1)
                    for n in ["factory", "v003", "v004", "combined"]
                ],
            )
    save(
        ROOT / "v004_transfer.json",
        dict(
            candidate=LOCK,
            grid=g,
            left_with_local_pose=l,
            right_fixed_chain=r,
            physical_release=False,
        ),
    )


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        run()
