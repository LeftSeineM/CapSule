"""Diagnostic local bundle. Screw observations constrain relative views. Tips stay held out."""

from cross_study import *
from localize65 import fit_plane
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from tower_perception import depth_geometry

# Four housing screw centers, two holes on each jaw. Read in physical order,
# not left-to-right pixel order. View 3 follows a rejected action and is quarantined.
SCREWS = np.array(
    [
        [
            [474, 91],
            [513, 129],
            [497, 149],
            [458, 111],
            [466.5, 182],
            [454, 211.5],
            [414, 135.5],
            [386, 154.5],
        ],
        [
            [454, 110],
            [484, 139],
            [473, 154],
            [442, 125],
            [447, 189],
            [437, 214],
            [404, 149],
            [381, 163],
        ],
        [
            [281, 56],
            [332, 46],
            [337, 70],
            [284, 80],
            [355, 115],
            [370, 144],
            [287, 127],
            [283, 159],
        ],
    ]
)
HOLD_HEAD = np.array(
    [[847, 356], [861, 407], [839, 430], [826, 377], [870, 489], [848, 524]]
)


def fit_rays(cams, uv):
    rays = np.stack(
        [c.world(rays_from_pixels(x, K, D, True)) for c, x in zip(cams, uv)]
    )
    m = np.eye(3) - rays[:, :, :, None] * rays[:, :, None, :]
    b = np.stack([v.origin for v in cams])
    return np.linalg.solve(m.sum(0), np.einsum("cnik,ck->ni", m, b)[..., None])[..., 0]


def bundle(cams, xyz, known, obs):
    def unpack(p):
        return [
            c.updated(v) for c, v in zip(cams, p[: 6 * len(cams)].reshape(-1, 6))
        ], p[len(cams) * 6 :].reshape(-1, 3)

    def err(p):
        poses, pts = unpack(p)
        return np.concatenate(
            [
                (native_pixels(c, np.vstack([xyz, pts])) - np.vstack([k, x])).ravel()
                for c, k, x in zip(poses, known, obs)
            ]
        )

    init = np.r_[np.zeros(6 * len(cams)), fit_rays(cams, obs).ravel()]
    fit = least_squares(err, init, loss="soft_l1", f_scale=1.5, max_nfev=45)
    if not fit.success:
        raise ValueError("nonconvergence")
    return unpack(fit.x)


def assess(cams, uv, head_uv, z):
    xyz = fit_rays(cams, uv)
    pr = head_pixels(xyz)
    return dict(
        world_xyz_mm=xyz * 1000,
        head_predicted_px=pr,
        head_error_px=np.linalg.norm(pr - head_uv, axis=1),
        height_vs_reference_mm=(xyz[:, 2] - z) * 1000,
        left_reprojection_px=[
            np.linalg.norm(native_pixels(c, xyz) - x, axis=1) for c, x in zip(cams, uv)
        ],
    )


def run():
    (x, u), (y, v) = landmarks()
    ref = scene()
    z = ref["board"]["center"][2]
    manual = load(T / "65_1219交叉测高_回执.json")["manual_pixels"]
    tips = np.array([manual[k] for k in VIEWS])
    prior = []
    local = []
    data = dict(
        screws=SCREWS, head_approx=HOLD_HEAD, constants=manual, results={}, quality={}
    )
    for ix, k in enumerate(VIEWS):
        samples = list(captures(k))
        r, f = samples[-1]
        pos = wrist(r["state"]["positions"])
        prior.append(pos)
        fit, _ = calibrate(x, u[:, ix + 1])
        local.append(fit)
        table = board_surface(
            decode_depth(f["depth"]), ref["scene"]["long"], ref["scene"]["long"]["dims"]
        )
        skews = [
            np.ptp([m["stamp_s"] for m in rr["frames"].values()]) for rr, _ in samples
        ]
        qspan = np.ptp([rr["state"]["q"] for rr, _ in samples], 0)
        uv = v[:, ix + 1]
        distorted = native_pixels(pos, y)
        pin = pos.project(y) @ K[:2, :2].T + K[:2, 2]
        loop = rays_from_pixels(distorted, K, D, True)
        check = native_pixels(pos, pos.origin + loop @ pos.R.T)
        data["quality"][k] = dict(
            max_capture_skew_s=max(skews),
            post_q_max_span=float(max(qspan)),
            joint_stamp_s=None,
            head_rgb_wh=rgb(f["head"]).shape[:2][::-1],
            wrist_wh=rgb(f["left"]).shape[:2][::-1],
            depth_wh=decode_depth(f["depth"]).shape[::-1],
            board=table,
            raw_to_pixels_roundtrip_max_px=np.max(
                np.linalg.norm(check - distorted, axis=1)
            ),
            ignore_distortion_px=np.linalg.norm(pin - uv, axis=1),
            factory_px=np.linalg.norm(distorted - uv, axis=1),
            local_px=px(fit, y, uv),
            center_change_mm=(fit.origin - pos.origin) * 1000,
            angle_change_deg=np.degrees(
                Rotation.from_matrix(pos.R.T @ fit.R).magnitude()
            ),
        )
    for n in (2, 3):
        anchors, points = bundle(
            local[:n], x, u[:, 1 : n + 1].transpose(1, 0, 2), SCREWS[:n]
        )
        for name, poses in [("fk", prior[:n]), ("pnp", local[:n]), ("bundle", anchors)]:
            rec = {}
            for lab, uv, hu in [
                ("knots", v[:, 1 : n + 1].transpose(1, 0, 2), v[:, 0]),
                ("tips", tips[:n], manual["head"]),
                ("screws", SCREWS[:n, :6], HOLD_HEAD),
            ]:
                rec[lab] = assess(poses, uv, hu, z)
            rec["camera_centers"] = [c.origin for c in poses]
            print(
                n,
                name,
                [
                    (k, round(np.median(rec[k]["head_error_px"]), 2))
                    for k in ("knots", "tips", "screws")
                ],
                np.round(rec["tips"]["height_vs_reference_mm"], 1),
            )
            data["results"][str(n) + "_" + name] = rec
    # Label jitter is a conditional sensitivity study, never an absolute confidence interval.
    rng = np.random.default_rng(1219)
    sensitivity = []
    for _ in range(120):
        u1 = u + rng.normal(size=u.shape) * 1.5
        p = np.array(
            [
                head.plane(ray, [0, 0, 1], [0, 0, h])
                for ray, h in zip(
                    rays_from_pixels(u1[:, 0], K0, D0, False),
                    x[:, 2] + rng.normal(size=len(x)) * 0.002,
                )
            ]
        )
        cal = [calibrate(p, u1[:, i])[0] for i in (1, 2)]
        pts = fit_rays(cal, tips[:2] + rng.normal(size=tips[:2].shape) * 1.5)
        sensitivity.append((pts[:, 2] - z) * 1000)
    data["sensitivity"] = dict(
        runs=len(sensitivity),
        seed=1219,
        label_sigma_px=1.5,
        height_sigma_mm=2,
        quantiles=np.percentile(sensitivity, [2.5, 50, 97.5], axis=0),
    )
    print(data["sensitivity"])
    save(ROOT / "bundle_results.json", data)


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        run()
