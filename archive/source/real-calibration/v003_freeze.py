"""Frozen before the independent v003 acquisition. Both-arm home-region candidate only."""

from v002_eval import (
    Series,
    components,
    vertices,
    silhouette,
    load,
    ROOT,
    SN,
    initial_scene,
    circle_center,
    knot,
)
from datasets import *
from scipy.optimize import least_squares
from scipy.ndimage import map_coordinates


def estimate(arm, im, pose, objects):
    ids, stats, centers, allowed = components(im)
    sign = 1 if arm == "right" else -1
    posts = sorted(
        [
            o
            for o in objects.values()
            if o["kind"] == "post" and sign * o["center"][1] > 0
        ],
        key=lambda x: -x["center"][0],
    )
    if len(posts) != 2:
        raise ValueError("ambiguous posts")
    matches = []
    targets = []
    for obj in posts:
        xyz = silhouette(vertices(obj), pose)
        if xyz is None:
            raise ValueError("projected outside")
        uv = native_pixels(pose, xyz, arm)
        a = cv2.contourArea(cv2.convexHull(uv.astype("f")))
        matches.append(
            [
                (
                    float(
                        np.linalg.norm(centers[i] - uv.mean(0))
                        + 18 * abs(np.log(stats[i, 4] / a))
                    ),
                    i,
                )
                for i in allowed
            ]
        )
        targets.append(xyz)
    pairs = sorted(
        (e + f, i, j) for e, i in matches[0] for f, j in matches[1] if i != j
    )
    if len(pairs) < 2 or pairs[0][0] > 95 or pairs[1][0] - pairs[0][0] < 10:
        raise ValueError("ambiguous assignment")
    fields = []
    for i in pairs[0][1:]:
        mask = (ids == i).astype("uint8")
        field = cv2.distanceTransform(1 - mask, cv2.DIST_L2, 5) - cv2.distanceTransform(
            mask, cv2.DIST_L2, 5
        )
        fields.append(cv2.GaussianBlur(field, (5, 5), 1.1))

    def errors(r):
        cam = pose.updated(np.r_[np.zeros(3), r])
        return [
            map_coordinates(
                field, native_pixels(cam, xyz, arm)[:, ::-1].T, order=1, mode="nearest"
            )
            for xyz, field in zip(targets, fields)
        ]

    d = np.zeros(3)
    for c in (10, 2):
        opt = least_squares(
            lambda t: np.r_[np.concatenate(errors(t)), 25 * t],
            d,
            jac="3-point",
            loss="soft_l1",
            f_scale=c,
            bounds=(-0.16, 0.16),
        )
        d = opt.x
    if (
        not opt.success
        or np.linalg.cond(opt.jac[:-3]) > 100
        or max(np.abs(d)) > 0.15
        or max(np.median(abs(e)) for e in errors(d)) > 4
    ):
        raise ValueError("quality")
    return d


def freeze():
    z = Series()
    a = load(ROOT / "v002_instances.json")
    reference = z.measurements("fixed")[0]
    objects = initial_scene(*reference)
    params = {}
    for arm in ["left", "right"]:
        estimates = []
        for p, f in z.measurements("fixed"):
            try:
                estimates.append(
                    estimate(
                        arm, rgb(f[arm]), wrist(p["state"]["positions"], arm), objects
                    )
                )
            except ValueError:
                continue
        params[arm] = dict(
            n=len(estimates),
            orientation_rad=(
                np.median(estimates, axis=0) if len(estimates) >= 3 else None
            ),
        )
    spec = dict(
        version="v003-rc1",
        serial=SN,
        calibration_sha256=digest(T / "calibration.json"),
        training=dict(
            session=a["new_session"],
            pose="v002 fixed",
            source=digest(ROOT / "v002_samples.zip"),
        ),
        training_model="rotation only in camera frame, 2 post shapes, median of >=3 snapshots",
        baseline_v002_right_rad=a["previous_correction"],
        candidate=params,
        valid_for="diagnostics in same white workspace; empty closed, two static reference posts, native wrist images, nominal 0.50m lift",
        preregistration=dict(
            exclude=[
                "all v003 preflight",
                "all v002 unsettled samples",
                "current data from fit",
                "changed or uncertain scene",
            ],
            fixed_tests="first five stationary native quadruples after freeze; separate right or left viewpoints only if health and visibility verified; initial and return are one pose group",
            target="right camera: board knot, tabletop hole; left camera: cap centroid, opposite board knot. Report missing. Both references must be identified before use.",
            required="two retained references per pose, no screen failure, both pixel residuals <=5, median gray>=60 all cameras, within-burst joint span <0.005 rad, intercamera skew <=150ms; absolute accuracy requires independent 3D reference P95<=5mm; no stable promotion without new held-out pose groups",
            no_fit_on_test=True,
            device_motion=False,
        ),
        approved_for_motion=False,
        stable=False,
    )
    file = ROOT / "v003_candidate.json"
    if file.exists():
        if load(file) != json.loads(json.dumps(spec, default=lambda x: x.tolist())):
            raise ValueError("immutable model")
    else:
        save(file, spec)
    print(params, digest(file))


if __name__ == "__main__":
    freeze()
