"""65 markerless table diagnostics. Never authorizes touch or movement."""

from v004_height import *
from v004_eval import frozen, LOCK
from scipy.spatial import Delaunay
from time import perf_counter


def blocked_contact():
    return dict(
        stage=4,
        scope="independent local Z cross-check only",
        status="blocked",
        motion=False,
        required=[
            "fresh device identity, ownership, healthy state, visibility, supervision and retreat",
            "documented and accepted local controlled probing skill with bounded stop travel",
            "calibrated normal force sensor mapping, units, noise, orientation and bias",
            "time-aligned first-contact pose and independent fingertip/tool geometry",
            "independent reference and bounded compliance, delay and tool deflection",
        ],
        estimated_contact_z_mm=None,
        uncertainty_mm=None,
    )


def check_table(serial, state, depth, model, xy):
    if serial != SERIAL:
        raise ValueError("identity")
    if (
        not np.all(
            np.isfinite(
                [state["lift_m"], state["head_pitch_rad"], state["head_yaw_rad"]]
            )
        )
        or abs(state["lift_m"] - 0.5) > 0.001
        or abs(state["head_pitch_rad"] - 0.17871) > 0.003
        or abs(state["head_yaw_rad"]) > 0.005
    ):
        raise ValueError("head pose")
    if (
        not isinstance(depth, np.ndarray)
        or depth.dtype != np.uint16
        or depth.shape != (400, 640)
    ):
        raise ValueError("depth")
    tiles, ids, _ = extract(depth, load(ROOT / "v002_instances.json")["scene"])
    if len(tiles) < 40:
        raise ValueError("insufficient coverage")
    par = np.array(model["slopes_mm_per_100_and_intercept"])
    if par.shape != (3,) or not np.isfinite(par).all():
        raise ValueError("model")
    e = tiles[:, 2] - design(tiles) @ par
    if np.percentile(abs(e), 95) > 4 or abs(np.median(e)) > 2:
        raise ValueError("table residual")
    xy = np.asarray(xy, float)
    if (
        xy.shape != (2,)
        or not np.isfinite(xy).all()
        or Delaunay(tiles[:, :2]).find_simplex(xy) < 0
    ):
        raise ValueError("outside support")
    return dict(
        table_reference_mm=float(design(xy[None, :])[0] @ par),
        n_tiles=len(tiles),
        residual_p95_mm=np.percentile(abs(e), 95),
        motion=False,
        absolute_accuracy_mm=None,
    )


def run():
    frozen()
    data = load(ROOT / "v004_height.json")
    scene = load(ROOT / "v002_instances.json")["scene"]
    result = []
    model = data["model"]
    for (session, i, state, diag, m, d), stored in zip(
        samples(), data["frames"], strict=True
    ):
        if m["sha256"] != stored["sha"]:
            raise ValueError("source")
        t = perf_counter()
        v = check_table(SERIAL, state, d, model, [600, 0])
        v["elapsed_ms"] = 1000 * (perf_counter() - t)
        tiles, ids, objs = extract(d, scene)
        if not result:
            masks = [
                (ids[:, 0] < 2),
                (ids[:, 0] >= 6),
                (ids[:, 1] < 3),
                (ids[:, 1] >= 7),
            ]
            pars = [fit(tiles[~mask]) for mask in masks]
            fixed = [np.median(tiles[~mask, 2]) for mask in masks]
        folds = {}
        for k, mask, p, b in zip(
            ["near", "far", "right", "left"],
            [ids[:, 0] < 2, ids[:, 0] >= 6, ids[:, 1] < 3, ids[:, 1] >= 7],
            pars,
            fixed,
        ):
            q = tiles[mask]
            folds[k] = dict(tilted_mm=q[:, 2] - design(q) @ p, flat_mm=q[:, 2] - b)
        ranges = {}
        for k, q in objs.items():
            h = q[:, 2] - design(q) @ model["slopes_mm_per_100_and_intercept"]
            ranges[k] = np.percentile(h, [10, 50, 90]) if len(q) >= 30 else None
        result.append(
            dict(
                session=session,
                index=i,
                normal_check=v,
                leave_region_out=folds,
                height_quantiles_mm=ranges,
            )
        )
    out = {}

    def stats(a):
        a = np.abs(np.concatenate(a))
        return dict(
            n=len(a), p50=np.median(a), p95=np.percentile(a, 95), maximum=max(a)
        )

    for k in folds:
        out[k] = {
            mode: stats([a["leave_region_out"][k][mode] for a in result[6:]])
            for mode in ["tilted_mm", "flat_mm"]
        }
    out["alternating"] = {
        mode: stats([a["residual_mm"][mode] for a in data["frames"][6:]])
        for mode in ["flat", "frozen", "local"]
    }
    print(out)
    for k in KEYS:
        print(k, np.median([a["height_quantiles_mm"][k] for a in result], axis=0))
    print("ms", np.median([a["normal_check"]["elapsed_ms"] for a in result]))
    save(
        ROOT / "v004_verified.json",
        dict(
            lens=LOCK,
            height_source=digest(ROOT / "v004_height.json"),
            step4=blocked_contact(),
            errors=out,
            rows=result,
            physical_release=False,
        ),
    )


if __name__ == "__main__":
    run()
