"""Ray-cast normalized fisheye pixels against oriented boxes; truth stays in evaluator."""

from markerless import *
from functools import lru_cache


@lru_cache
def rays(side):
    yy, xx = np.indices((480, 640))
    uv = np.stack((xx.ravel(), yy.ravel()), axis=1)
    xy = cv2.fisheye.undistortPoints(
        uv.astype(float).reshape(-1, 1, 2), *lens(side)
    ).reshape(-1, 2)
    valid = np.isfinite(xy).all(1) & (abs(xy) < 20).all(1)
    return np.c_[xy[valid], np.ones(valid.sum())], valid


def render(cam, objects, side, seed, blank=False):
    camera_rays, valid = rays(side)
    world = cam.world(camera_rays)
    im = np.full((len(valid), 3), [192.0, 195.0, 197.0])
    if not blank:
        for ob in objects.values():
            a = np.array(ob["axis"])
            a /= np.linalg.norm(a)
            rot = np.array([[*a, 0.0], [a[1], -a[0], 0.0], [0.0, 0.0, 1.0]])
            center = np.r_[ob["center"][:2], ob["support_z"] + ob["dims"][2] / 2]
            xyz = (cam.origin - center) @ rot.T
            lr = world @ rot.T
            half = np.asarray(ob["dims"]) / 2
            u = (-half - xyz) / lr
            v = (half - xyz) / lr
            near = np.maximum(0, np.min(np.stack((u, v)), axis=0).max(axis=1))
            far = np.maximum(u, v).min(axis=1)
            im[np.flatnonzero(valid)[near < far]] = [145, 171, 192]
    im = im.reshape(480, 640, 3)
    rng = np.random.default_rng(seed)
    return np.clip(
        cv2.GaussianBlur(im, (5, 5), 1.1) + rng.normal(0, 2, im.shape), 0, 255
    ).astype("uint8")


def run():
    objs = initial_scene(*list(captures("initial"))[-1])
    rng = np.random.default_rng(1219)
    rows = []
    for posture in ["view1", "view2", "hover", "aligned"]:
        r, _ = list(captures(posture))[-1]
        nominal = wrist(r["state"]["positions"])
        ref_cam, ref_fit = outline_fit(
            render(nominal, objs, "left", 19), nominal, objs, "left"
        )
        for i, mag in enumerate([0.001, 0.002, 0.003, 0.005, 0.010, 0.020, 0.050]):
            axis = rng.normal(size=3)
            axis /= np.linalg.norm(axis)
            turn = rng.normal(size=3)
            turn /= np.linalg.norm(turn)
            true = nominal.updated(np.r_[mag * axis, np.deg2rad(2) * turn])
            image = render(true, objs, "left", i)
            rec = dict(
                pose=posture,
                simulation=True,
                translation_mm=mag * 1000,
                rotation_deg=2.0,
                seed=i,
            )
            try:
                pred, fit = outline_fit(image, nominal, objs, "left")
                delta_est = pred.origin - ref_cam.origin
                delta_true = true.origin - nominal.origin
                rec.update(
                    relative_error_mm=np.linalg.norm(delta_est - delta_true) * 1000,
                    relative_translation_vector_mm=delta_est * 1000,
                    truth_translation_vector_mm=delta_true * 1000,
                    translation_error_mm=1000
                    * np.linalg.norm(pred.origin - true.origin),
                    rotation_error_deg=np.degrees(
                        Rotation.from_matrix(pred.R.T @ true.R).magnitude()
                    ),
                    fit_median_px=fit["median_after"],
                    bound_ratio=fit["bound_ratio"],
                    condition=fit["condition"],
                )
            except ValueError as ex:
                rec["rejected"] = str(ex)
            rows.append(rec)
        try:
            outline_fit(render(nominal, objs, "left", 0, True), nominal, objs, "left")
            raise AssertionError("blank view admitted")
        except ValueError:
            pass
    summary = []
    for scale in [1, 2, 3, 5, 10, 20, 50]:
        a = [
            r
            for r in rows
            if r["translation_mm"] == scale and "translation_error_mm" in r
        ]
        print(scale, len(a), np.round([x["translation_error_mm"] for x in a], 2))
        summary.append(
            dict(
                relative_median_mm=(
                    np.median([x["relative_error_mm"] for x in a]) if a else None
                ),
                scale_mm=scale,
                solved=len(a),
                median_translation_mm=(
                    np.median([x["translation_error_mm"] for x in a]) if a else None
                ),
                median_rotation_deg=(
                    np.median([x["rotation_error_deg"] for x in a]) if a else None
                ),
            )
        )
    save(
        ROOT / "synthetic.json",
        dict(rows=rows, summary=summary, blank_views_rejected=4, seed=1219),
    )


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        run()
