"""Offline 65-only lens ablation. No robot transport. Preserve all versioned inputs."""

from grid_study import *
from scipy.optimize import least_squares


def raw_data(side):
    examples = pose_groups(collect(), side)
    reps = [
        next(x for x in examples if x["group"] == k)
        for k in sorted({x["group"] for x in examples})
    ]
    data = []
    for rec in reps:
        f = T / (rec["id"] + "_" + side + ".jpg")
        im = cv2.cvtColor(rgb(f.read_bytes()), cv2.COLOR_BGR2GRAY)
        x = pixels(rec["prior"], rec["obs"], side)
        start = np.ascontiguousarray(x.astype("f").reshape(-1, 1, 2))
        out = cv2.cornerSubPix(
            im,
            start.copy(),
            (4, 4),
            (-1, -1),
            (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.005),
        ).reshape(-1, 2)
        good = np.linalg.norm(out - x, axis=1) < 2.0
        data.append(
            dict(
                source=f.name,
                sha=digest(f),
                group=rec["group"],
                points=out.astype(float),
                valid=good,
            )
        )
    return data


def refine(side, training):
    K, D = lens(side)

    def params(p):
        k = K.copy()
        k[0, 0] += p[0]
        k[1, 1] += p[1]
        k[0, 2] += p[2]
        k[1, 2] += p[3]
        return k, D + p[4:8]

    def project(t, k, d):
        return cv2.fisheye.projectPoints(grid.reshape(-1, 1, 3), t[:3], t[3:], k, d)[
            0
        ].reshape(-1, 2)

    pose_params = []
    for row in training:
        rays = rays_from_pixels(row["points"], K, D, True)
        cam = optical(rays, row["valid"])
        pose_params.append(
            np.r_[Rotation.from_matrix(cam.R.T).as_rotvec(), -cam.R.T @ cam.origin]
        )

    def residual(p):
        k, d = params(p)
        errors = [
            (project(t, k, d) - row["points"])[row["valid"]].ravel()
            for row, t in zip(training, p[8:].reshape(-1, 6))
        ]
        prior = p[:8] / np.array([5.0, 5.0, 5.0, 5.0, 0.02, 0.025, 0.025, 0.025]) * 0.35
        return np.r_[np.concatenate(errors), prior]

    x0 = np.r_[np.zeros(8), np.ravel(pose_params)]
    opt = least_squares(
        residual, x0, loss="soft_l1", f_scale=0.45, max_nfev=80, x_scale="jac"
    )
    if not opt.success:
        raise ValueError("fit rejected")
    k, d = params(opt.x)
    theta = np.linspace(0, 1.27, 240)
    slope = 1 + sum((2 * i + 3) * c * theta ** (2 * i + 2) for i, c in enumerate(d))
    if slope.min() <= 0:
        raise ValueError("nonmonotonic lens within ROI")
    return k, d, float(np.min(slope))


def heldout(row, model):
    k, d = model
    rays = rays_from_pixels(row["points"], k, d, True)
    use = fitmask & row["valid"]
    test = (~fitmask) & row["valid"]
    if use.sum() < 20 or test.sum() < 20:
        raise ValueError("corners")
    c = optical(rays, use)
    local = c.local(grid[test])
    uv = cv2.fisheye.projectPoints(
        local.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), k, d
    )[0].reshape(-1, 2)
    err = np.linalg.norm(uv - row["points"][test], axis=1)
    plane = c.plane(rays[test], [0, 0, 1], [0, 0, 0])
    return dict(
        median_px=np.median(err),
        p95_px=np.percentile(err, 95),
        count=len(err),
        plane_error_mm=np.median(np.linalg.norm(plane - grid[test], axis=1)) * 1000,
    )


def run():
    result = {}
    for side in ["left", "right"]:
        data = raw_data(side)
        train = [r for r in data if r["group"] % 4]
        test = [r for r in data if not r["group"] % 4]
        k, d, derivative = refine(side, train)
        outcomes = [
            dict(
                pose=x["group"],
                factory=heldout(x, lens(side)),
                lens_only=heldout(x, (k, d)),
            )
            for x in test
        ]
        print(
            side,
            "retained",
            sum(int(x["valid"].sum()) for x in data),
            "pose count",
            len(data),
        )
        print("K", k, "D", d, "d min", derivative)
        print(
            "medians",
            np.round(
                [
                    [r["factory"]["median_px"], r["lens_only"]["median_px"]]
                    for r in outcomes
                ],
                3,
            ),
        )
        print(
            "p95s",
            np.round(
                [[r["factory"]["p95_px"], r["lens_only"]["p95_px"]] for r in outcomes],
                3,
            ),
        )
        result[side] = dict(
            train=[v["group"] for v in train],
            test=outcomes,
            calibration_k=k,
            calibration_d=d,
            derivative_min=derivative,
            records=data,
            physical_use=False,
        )
    save(ROOT / "v004_lens.json", result)


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        run()
