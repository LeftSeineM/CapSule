"""Static head RGB-D scene. Pass explicit feedback and nominal dimensions, no actuation."""

from v014_check import *
from markerless import wood_mask
from scipy.spatial import ConvexHull
import cv2

P = ROOT / "v014_frozen.json"
FIX = "b58295418c8919c8ef352410bdb81c6c66a084690a18e3122ce3b07aefd75c35"


def relative(a, scale):
    xy = np.array(a["xy_from_plane_mm"]) * scale
    Q = xy.reshape(6, 9, 2)
    dx = np.linalg.norm(Q[:, 0] - Q[:, -1], axis=1)
    dy = np.linalg.norm(Q[0] - Q[-1], axis=1)
    x = grid[:, :2]
    u = x[use].mean(0)
    v = xy[use].mean(0)
    U, _, V = np.linalg.svd((x[use] - u).T @ (xy[use] - v))
    e = np.linalg.norm((x[~use] - u) @ U @ V + v - xy[~use], axis=1)
    return dict(
        x8_mm=np.median(dx), y5_mm=np.median(dy), relative_xy_mm=pct(e), errors=e
    )


def plank(im, j, plane):
    # Estimate geometry of a single fully visible pale long plank. 20 mm is an independent prior.
    target = plane + [0.0, 0.0, 20.0]
    gray = cv2.GaussianBlur(
        cv2.cvtColor(im, cv2.COLOR_BGR2GRAY).astype("f"), (5, 3), 0.8
    )
    mask = wood_mask(im)
    n, ids, st, _ = cv2.connectedComponentsWithStats(mask)
    candidates = []
    for i, (x, y, w, h, area) in enumerate(st[1:], 1):
        if (
            area < 5000
            or w < 170
            or h < 25
            or x <= 3
            or y <= 3
            or x + w >= im.shape[1] - 3
            or y + h >= im.shape[0] - 3
        ):
            continue
        edges = []
        for u in range(x + 8, x + w - 8):
            ys = np.where(ids[:, u] == i)[0]
            if len(ys) < 22:
                continue
            a, c = ys[[0, -1]]
            v = np.arange(round(a + 0.48 * (c - a)), c)
            edge = gray[v - 2, u] - gray[v + 2, u]
            k = int(v[edge.argmax()])
            if edge.max() < 20 or k - a < 18:
                continue
            edges.append([[u, a], [u, k]])
        if len(edges) < 0.65 * w:
            continue
        a = ortho(np.reshape(edges, (-1, 2)), target, j)[:, :2].reshape(-1, 2, 2)
        middle = a.mean(axis=1)
        axis = np.linalg.svd(middle - np.median(middle, 0), full_matrices=False)[2][0]
        if axis[1] < 0:
            axis = -axis
        perp = np.array([axis[1], -axis[0]])
        offsets = np.median(a @ perp, axis=0)
        width = abs(np.diff(offsets)[0])
        err = abs(a @ perp - offsets)
        p95 = float(np.percentile(err, 95))
        v, u = np.where(ids == i)
        xy = ortho(np.c_[u, v], target, j)[:, :2]
        stripe = xy[(xy @ perp > min(offsets) + 5) & (xy @ perp < max(offsets) - 5)]
        limits = np.percentile(stripe @ axis, [0.3, 99.7])
        length = np.ptp(limits)
        if not (320 < length < 415 and 45 < width < 86 and p95 < 9):
            continue
        center = limits.mean() * axis + offsets.mean() * perp
        corners = np.array(
            [
                center + u * width / 2 * perp + v * length / 2 * axis
                for u, v in [(1, 1), (1, -1), (-1, -1), (-1, 1)]
            ]
        )
        candidates.append(
            dict(
                center_xy_mm=center,
                axis=axis,
                width_mm=width,
                length_mm=length,
                yaw_deg=np.degrees(np.arctan2(axis[1], axis[0])),
                edge_p95_mm=p95,
                corners_xy_mm=corners,
                prior_thickness_mm=20,
            )
        )
    if len(candidates) != 1:
        return None
    return candidates[0]


def object_stats(frames, m):
    reports = []
    for t, d, j, f in frames:
        obj = plank(rgb(f["head"]), j, m["plane"])
        if obj is None:
            continue
        axis = obj["axis"]
        perp = np.array([axis[1], -axis[0]])
        q = cloud(d, j)
        uv = q[:, :2] - obj["center_xy_mm"]
        region = (abs(uv @ axis) < obj["length_mm"] / 2 - 10) & (
            abs(uv @ perp) < obj["width_mm"] / 2 - 8
        )
        heights = q[region, 2] - design(q[region]) @ m["plane"]
        obj["depth_points"] = len(heights)
        if len(heights):
            obj["height_p10_p50_p90_mm"] = np.percentile(heights, [10, 50, 90])
        reports.append(obj)
    if not reports:
        return dict(valid=0, frames=len(frames))
    xy = np.median([s["center_xy_mm"] for s in reports], axis=0)
    axis = np.median([s["axis"] for s in reports], axis=0)
    axis /= np.linalg.norm(axis)
    along = (X - xy[0]) * axis[0] + (Y - xy[1]) * axis[1]
    across = (X - xy[0]) * axis[1] - (Y - xy[1]) * axis[0]
    box = (abs(along) < 188) & (abs(across) < 33)
    return dict(
        valid=len(reports),
        frames=len(frames),
        xy_mm=xy,
        axis=axis,
        dims_mm=np.median([[a["length_mm"], a["width_mm"]] for a in reports], axis=0),
        yaw_deg=np.median([a["yaw_deg"] for a in reports]),
        depth_cells=int(box.sum()),
        depth_raised_fraction=np.mean(m["status"][box] == 2),
        depth_unknown_fraction=np.mean(m["status"][box] == 0),
        xy_range_mm=np.ptp([a["center_xy_mm"] for a in reports], axis=0),
        rows=reports,
    )


def evaluate():
    assert digest(P) == FIX
    frozen = load(P)
    assert digest(ROOT / "v014_table.npz") == frozen["baseline_plane_hash"]
    for k, h in frozen["source"].items():
        assert digest(ROOT / f"v014_board_{k}.json") == h
    d = load(ROOT / "v014_board_C.json")
    relative_result = {}
    for name, scale in [("nominal", 1.0), ("AB_scale", frozen["scale"])]:
        a = [relative(v, scale) for v in d["details"] if v["found"]]
        relative_result[name] = dict(
            holdout_xy=pct(np.concatenate([v["errors"] for v in a])),
            span_median_mm=np.median([[v["x8_mm"], v["y5_mm"]] for v in a], 0),
        )
    out = {}
    no = load(ROOT / "v014_noboard.json")["source"]
    start = time.perf_counter()
    for k, path in dict(**load(ROOT / "v014_inputs.json"), D=no).items():
        rows, meta = raw_burst(S / path)
        t = time.perf_counter()
        m = build(SN, [v[:3] for v in rows])
        duration = time.perf_counter() - t
        if k == "D":
            assert not any(detect(rgb(v[-1]["head"])) is not None for v in rows)
            np.savez_compressed(ROOT / "v014_markerless.npz", **m)
        out[k] = dict(
            data=path,
            quality=meta,
            fit=m["plane"],
            build_seconds=duration,
            plank=object_stats(rows, m),
        )
        o = out[k]["plank"]
        print(
            k,
            len(rows),
            o["valid"],
            o.get("xy_mm"),
            o.get("dims_mm"),
            o.get("yaw_deg"),
            o.get("depth_raised_fraction"),
        )
    a = read(ROOT / "v014_sceneA.npz")
    base = read(ROOT / "v014_table.npz")
    res = dict(
        C_relative=relative_result,
        stages=out,
        without_board=compare(a, m),
        across_layout=compare(base, m),
        table_center_range_mm=np.ptp([d["fit"][2] for d in out.values()]),
        count={k: int((m["status"] == i).sum()) for i, k in enumerate(CODES)},
        probe=query(m, 540, 0, 20),
        wall_s=time.perf_counter() - start,
        deploy=False,
    )
    print("test", relative_result, "without board", res["without_board"])
    if all(d["plank"]["valid"] for d in out.values()):
        xy = np.array([d["plank"]["xy_mm"] for d in out.values()])
        res["plank_xy_span_mm"] = np.ptp(xy, axis=0)
        res["plank_AD_difference_mm"] = np.linalg.norm(xy[0] - xy[-1])
        res["plank_yaw_span_deg"] = np.ptp(
            [d["plank"]["yaw_deg"] for d in out.values()]
        )
    save(ROOT / "v014_validation.json", res)


if __name__ == "__main__":
    evaluate()
