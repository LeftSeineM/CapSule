"""Unseen-object test: refit per exposure, remove entire target from reference silhouettes."""

from markerless import *
from replay_localization65 import positions
from scipy.ndimage import map_coordinates
from collections import Counter


def split_mask(im, high=False):
    # Predeclared for the downward wrist view, separate the central long component.
    # No correspondences are fitted on the removed component.
    mask = wood_mask(im)
    if high:
        b, g, r = im.astype("f").transpose(2, 0, 1)
        m = ((r - b > 24) & (r > 75) & (g > b)).astype("uint8")
        # Use high-chroma cores only to split merged wood regions.
        _, labels, stats, _ = cv2.connectedComponentsWithStats(m)
        retain = stats[:, 4] > 260
        retain[0] = False
        m = retain[labels].astype("uint8")
        mask = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), "uint8"))
    _, ids, stats, centers = cv2.connectedComponentsWithStats(mask)
    eligible = []
    for i, (x, y, w, h, area) in enumerate(stats[1:], 1):
        if h < 200 or area < 9000 or h < 1.5 * w or abs(centers[i, 0] - 320) > 140:
            continue
        eligible.append((abs(centers[i, 0] - 320), i))
    if not eligible:
        return None, None
    eligible.sort()
    if len(eligible) > 1 and eligible[1][0] - eligible[0][0] < 50:
        return None, None
    target = ids == eligible[0][1]
    return (mask & ~target).astype("uint8"), target.astype("uint8")


def score(im, prior, obj, side, strict=True, high=False):
    boards = [(k, v) for k, v in obj.items() if v["kind"] == "long"]
    if len(boards) != 1:
        return dict(status="identity")
    name, b = boards[0]
    shape = silhouette(vertices(b), prior)
    if shape is None:
        return dict(status="target_outside")
    uv = native_pixels(prior, shape, side)
    x, y = uv.T
    use = (x > 40) & (x < 600) & (y > 30) & (y < 245)
    if use.sum() < 25:
        return dict(status="target_occluded")
    anchors, isolated = split_mask(im, high) if strict else (None, None)
    if strict and anchors is None:
        return dict(status="ambiguous_component")
    try:
        camera, info = outline_fit(
            im,
            prior,
            {k: v for k, v in obj.items() if k != name},
            side,
            anchor_mask=anchors,
        )
    except (ValueError, cv2.error) as err:
        return dict(status="too_few_anchors", detail=str(err))
    # Quality control is based entirely on the other objects.
    trusted = sum(
        v["median_px"] < 4 and v["fraction_within_4px"] > 0.60
        for v in info["fit"].values()
    )
    gate = bool(
        info["solver_converged"]
        and trusted >= 3
        and info["bound_ratio"] < 0.97
        and info["condition"] < 250
    )
    mask = isolated if strict else wood_mask(im)
    signed = cv2.distanceTransform(1 - mask, cv2.DIST_L2, 5) - cv2.distanceTransform(
        mask, cv2.DIST_L2, 5
    )

    def energy(p):
        uv = native_pixels(p, shape[use], side)
        return np.median(
            abs(
                map_coordinates(
                    signed, uv[:, ::-1].T, order=1, mode="constant", cval=100
                )
            )
        )

    return dict(
        status="retained" if gate else "poor_fit",
        before=energy(prior),
        after=energy(camera),
        trusted=trusted,
        fit=info,
        origin=camera.origin,
        rotation=camera.R,
    )


def report(rows):
    retained = [r for r in rows if r["status"] == "retained"]
    return dict(
        n=len(rows),
        counts=Counter(r["status"] for r in rows),
        by_group=Counter(r["group"] for r in retained),
        before_px=metrics([r["before"] for r in retained]),
        after_px=metrics([r["after"] for r in retained]),
        worse=sum(r["after"] > r["before"] for r in retained),
    )


def run(strict=True):
    data = []
    with zipfile.ZipFile(T / "65_定位_复现.zip") as z:

        def images(r):
            return {
                k: z.read("media/" + v.replace(chr(92), "/"))
                for k, v in r["files"].items()
            }

        refs = [initial_scene(None, images(r)) for r in json.loads(z.read("refs.json"))]
        groups = {}
        for r in json.loads(z.read("eval.json")):
            for side in ("left", "right"):
                pre = wrist(positions(r["state"]), side)
                group = groups.setdefault((r["group"], side), [])
                if any(
                    np.linalg.norm(pre.origin - o.origin) < 0.004
                    and np.linalg.norm(pre.R - o.R) < 0.05
                    for o in group
                ):
                    continue
                group.append(pre)
                im = rgb(z.read("media/" + r["files"][side].replace(chr(92), "/")))
                data.append(
                    dict(
                        id=r["id"],
                        group=r["group"],
                        side=side,
                        **score(im, pre, refs[r["group"]], side, strict)
                    )
                )
    with zipfile.ZipFile(T / "65_标高_复算.zip") as z:

        def source(k):
            r = json.loads(z.read(k + "/records.json"))["records"][-1]
            return r, {n: z.read(k + "/" + f["file"]) for n, f in r["frames"].items()}

        ref = initial_scene(*source("check1"))
        for k in ("h1", "h2", "h3"):
            r, f = source(k)
            for side in ("left", "right"):
                data.append(
                    dict(
                        id=k,
                        group=5,
                        side=side,
                        **score(
                            rgb(f[side]),
                            wrist(r["state"]["positions"], side),
                            ref,
                            side,
                            strict,
                        )
                    )
                )
    ref = initial_scene(*list(captures("initial"))[-1])
    for lab in ("view1", "view2", "view3", "hover", "aligned"):
        x, f = list(captures(lab))[-1]
        for s in ("left", "right"):
            data.append(
                dict(
                    id=lab,
                    group=6,
                    side=s,
                    **score(
                        rgb(f[s]), wrist(x["state"]["positions"], s), ref, s, strict
                    )
                )
            )
    for g in range(7):
        x = report([v for v in data if v["group"] == g])
        print(
            g,
            x["counts"],
            [
                round((x[k] or {}).get("median", -1), 2)
                for k in ["before_px", "after_px"]
            ],
            x["worse"],
        )
    summary = report([r for r in data if r["group"] < 5])
    print(summary)
    save(
        ROOT / ("heldout_results.json" if strict else "markerless_eval.json"),
        dict(
            earlier=summary,
            by_group={
                i: report([v for v in data if v["group"] == i]) for i in range(7)
            },
            records=data,
        ),
    )


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        run(False)
        run(True)
