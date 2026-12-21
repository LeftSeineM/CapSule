"""Retrospective experimental design using measured configurations, never executable targets."""

from grid_study import *
from cross_study import VIEWS, landmarks, px
from robot import LIMIT
from collections import Counter
from scipy.linalg import svd


def jacobian(samples, side, joint_offsets=False):
    def residual(d):
        trial = []
        for sample in samples:
            b = dict(sample)
            if joint_offsets:
                j = b["joints"].copy()
                for i in range(6):
                    j[f"{side}_arm_joint{i+1}"] += d[9 + i]
                b["prior"] = wrist(j, side)
            trial.append(b)
        return error(d[:9], pack(trial), fitmask).ravel()

    units = 15 if joint_offsets else 9
    jac = np.stack(
        [((residual(v) - residual(-v)) / 2) for v in np.eye(units) * 0.001], axis=1
    )
    return jac


def select_next_best_view(information, candidates):
    """Parameter information gain in nats, adjusted for normalized travel cost.
    No motion path is generated. Ineligible views are individually reported.
    """
    results = []
    for item in candidates:
        if not item["visible"] or not item["in_limits"] or not item["geometry_valid"]:
            continue
        J = item["J"]
        new = information + J.T @ J
        gain = (np.linalg.slogdet(new)[1] - np.linalg.slogdet(information)[1]) / 2
        results.append(
            dict(
                index=item["index"],
                gain=gain,
                score=gain / (1 + item["travel"]),
                travel=item["travel"],
            )
        )
    if not results:
        return None
    return max(results, key=lambda a: a["score"])


def arm_eval(rows, side):
    a = pose_groups(rows, side)
    reps = [
        next(x for x in a if x["group"] == g) for g in sorted({x["group"] for x in a})
    ]
    ids = np.arange(len(reps))
    tests = ids[::4]
    train = np.setdiff1d(ids, tests)
    sources = [reps[i] for i in train]
    comb = jacobian(sources, side, True)
    _, sing, vt = svd(comb, full_matrices=False)

    def coord(i):
        a = reps[i]
        return np.array([a["joints"][f"{side}_arm_joint{j+1}"] for j in range(6)])

    # Selection using only the known board, nominal poses, and predicted rays.
    Js = {i: jacobian([reps[i]], side) / 2 for i in train}

    def pred(i):
        a = reps[i]
        camera = a["prior"]
        G = a["worldgrid"]
        pts = grid @ G[:3, :3].T + G[:3, 3]
        uv = native_pixels(camera, pts, side)
        edges = np.logical_and(uv > 5, uv < [635, 475]).all(axis=1)
        return count_visible(edges), np.min(camera.local(pts)[:, 2]) > 0.08

    def count_visible(x):
        return bool(np.mean(x) >= 0.8)

    def design(policy, rng):
        info = np.eye(9) * 0.01
        history = []
        sel = []
        for step in range(6):
            available = []
            for i in train:
                if i in sel:
                    continue
                x = coord(i)
                v, good = pred(i)
                available.append(
                    dict(
                        J=Js[i],
                        index=int(i),
                        travel=(
                            float(np.linalg.norm(x - coord(sel[-1]))) if sel else 0.0
                        ),
                        visible=v,
                        geometry_valid=good,
                        in_limits=bool((x >= LIMIT[0]).all() and (x <= LIMIT[1]).all()),
                    )
                )
            passing = [
                x
                for x in available
                if x["visible"] and x["geometry_valid"] and x["in_limits"]
            ]
            if not passing:
                break
            if policy == "gain":
                choice = select_next_best_view(info, available)
            elif policy == "random":
                choice = passing[int(rng.integers(len(passing)))]
            else:
                choice = max(
                    passing,
                    key=lambda e: min(
                        (np.linalg.norm(coord(e["index"]) - coord(k)) for k in sel),
                        default=0,
                    ),
                )
            i = choice["index"]
            sel.append(i)
            info += Js[i].T @ Js[i]
            if step >= 2:
                d = fit([reps[h] for h in sel])
                test = []
                for h in tests:
                    entry = reps[h]
                    base = entry["prior"]
                    a = base.updated(d)
                    fitted = Pose(a.origin + d[6:], a.R)
                    G = entry["worldgrid"]
                    gt = pixels(base, entry["obs"][~fitmask], side)
                    uv = native_pixels(
                        fitted, grid[~fitmask] @ G[:3, :3].T + G[:3, 3], side
                    )
                    test.append(np.median(np.linalg.norm(gt - uv, axis=1)))
                history.append(
                    dict(
                        n=len(sel),
                        indices=sel.copy(),
                        heldout_per_pose_px=test,
                        median_px=np.median(test),
                        logdet=np.linalg.slogdet(info)[1],
                    )
                )
        return history

    rng = np.random.default_rng(20261219)
    gain = design("gain", rng)
    dist = design("distance", rng)
    rand = [design("random", rng) for _ in range(20)]
    result = dict(
        poses=[x["id"] for x in reps],
        unseen_indices=tests,
        train_indices=train,
        singular_values=sing,
        rank_rel_1e_4=int(sum(sing > sing[0] * 1e-4)),
        weakest_direction=vt[-1],
        gain=gain,
        distance=dist,
        random_median_px=np.median(
            [[v["median_px"] for v in sub] for sub in rand], axis=0
        ),
        random_runs=rand,
    )
    print(
        side,
        "rank",
        result["rank_rel_1e_4"],
        "smallest SV",
        sing[-4:],
        "IG",
        [(v["n"], round(v["median_px"], 2)) for v in gain],
        "dist",
        [round(v["median_px"], 2) for v in dist],
        "random",
        np.round(result["random_median_px"], 2),
    )
    return result


def generalization():
    (x, u), (y, v) = landmarks()
    old = load(ROOT / "grid_results.json")
    scene = load(ROOT / "cross_results.json")
    d = np.array(old["left"]["candidate_full_fit"])
    config = []
    out = {}
    for k in VIEWS:
        s = scene[k]
        r, _ = list(captures(k))[-1]
        p = wrist(r["state"]["positions"])
        config.append(
            (
                p,
                np.r_[
                    p.R.T @ (np.asarray(s["origin"]) - p.origin),
                    Rotation.from_matrix(p.R.T @ s["R"]).as_rotvec(),
                ],
            )
        )
    for i, (cam, correction) in enumerate(config):
        adj = cam.updated(d)
        adjusted = Pose(adj.origin + d[6:], adj.R)
        methods = dict(
            factory=cam,
            chess_global=adjusted,
            scene_pnp=cam.updated(correction),
            view1_orientation=cam.updated(config[0][1] * [0, 0, 0, 1, 1, 1]),
        )
        out[VIEWS[i]] = {k: px(p, y, v[:, i + 1]) for k, p in methods.items()}
    print(
        {
            m: np.median([entry[m] for entry in list(out.values())[:2]])
            for m in out[VIEWS[0]]
        }
    )
    return out


def run():
    rows = collect()
    save(
        ROOT / "active_results.json",
        dict(
            offline=True,
            source="chess poses, retrospective only; collision, cable and reset not certified",
            left=arm_eval(rows, "left"),
            right=arm_eval(rows, "right"),
            cross_scene=generalization(),
        ),
    )


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        run()
