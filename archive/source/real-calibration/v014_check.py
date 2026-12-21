"""Chessboard is validation only. Table reconstruction never depends on a board."""

from datasets import *
from table65 import *
from v002_plan import burst
from scipy.spatial.transform import Rotation
from scipy.ndimage import binary_erosion
import time

S = W / ".tmp/height65_dec19"
PITCH = 23.4
grid = np.c_[(np.mgrid[:9, :6].T.reshape(-1, 2) - [4, 2.5]) * PITCH, np.zeros(54)]
use = np.arange(54) % 2 == 0


def pct(e):
    a = np.abs(np.array(e))
    if a.size == 0:
        return dict(n=0)
    return dict(n=len(a), p50=np.median(a), p95=np.percentile(a, 95), max=a.max())


def raw_burst(folder):
    rows = []
    meta = []
    for p in sorted(folder.glob("[0-9]*.json"), key=lambda v: int(v.stem)):
        a = load(p)
        assert a["sn"] == SN and set(a["frames"]) == {"head", "depth", "left", "right"}
        f = {k: (folder / v[1]).read_bytes() for k, v in a["frames"].items()}
        assert all(
            hashlib.sha256(f[k]).hexdigest() == v[2] for k, v in a["frames"].items()
        )
        j = a["q1"][1]
        d = decode_depth(f["depth"])
        skew = np.ptp([v[0] for v in a["frames"].values()])
        dj = max(abs(j[k] - a["q0"][1][k]) for k in j if "wheel" not in k)
        valid = bool(skew <= 0.15 and dj < 0.005)
        meta.append(dict(index=int(p.stem), skew_ms=1000 * skew, span=dj, valid=valid))
        if valid:
            rows.append((a["frames"]["depth"][0], d, j, f))
    return rows, meta


def frames(name):
    f = burst(S / "v013_live" / name)
    return [
        (
            x["frames"]["depth"]["stamp_s"],
            decode_depth(b["depth"]),
            x["state"]["positions"],
            b,
        )
        for x, b in f
    ]


def ortho(uv, c, j):
    o, R = optics(j, True)
    xy = cv2.undistortPoints(np.array(uv, float).reshape(-1, 1, 2), K0, D0).reshape(
        -1, 2
    )
    rays = np.c_[xy, np.ones(len(xy))] @ R.T
    n = np.r_[-c[:2] / 100, 1.0]
    k = (c[2] - 6 * c[0] - o @ n) / (rays @ n)
    if not np.isfinite(k).all() or np.any(k <= 0):
        raise ValueError("invalid ray")
    return o + rays * k[:, None]


def pix(xyz, j):
    o, R = optics(j, True)
    xyz = (xyz - o) @ R
    if np.any(xyz[:, 2] <= 0):
        raise ValueError("behind")
    return cv2.projectPoints(xyz, np.zeros(3), np.zeros(3), K0, D0)[0].reshape(-1, 2)


def detect(im):
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    ok, u = cv2.findChessboardCornersSB(
        g, (9, 6), cv2.CALIB_CB_ACCURACY | cv2.CALIB_CB_EXHAUSTIVE
    )
    if not ok:
        return None
    uv = u.reshape(54, 2).astype(float)
    if uv[8, 0] < uv[0, 0]:
        uv = uv[::-1].copy()
    return uv


def analyze_board(row, plane):
    ts, d, j, f = row
    uv = detect(rgb(f["head"]))
    if uv is None:
        return dict(found=False)
    # Two separate calculations: rigid 3-D board PnP, and rays onto a depth-only plane.
    ok, r, t = cv2.solvePnP(grid[use], uv[use], K0, D0, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError("PnP failed")
    fit = cv2.projectPoints(grid, r, t, K0, D0)[0].reshape(-1, 2)
    px = np.linalg.norm(fit[~use] - uv[~use], axis=1)
    o, R = optics(j, True)
    pnp = (grid @ cv2.Rodrigues(r)[0].T + t.ravel()) @ R.T + o
    p = ortho(uv, plane, j)
    g = p.reshape(6, 9, 3)
    du = (g[:, -1] - g[:, 0]).mean(0)
    dv = (g[-1] - g[0]).mean(0)
    # Metric rigid fit to the alternating points. Free translation/yaw, no fitted scale.
    ref = grid[:, :2]
    dst = p[:, :2]
    cx = dst[use].mean(0)
    cy = ref[use].mean(0)
    U, _, V = np.linalg.svd((ref[use] - cy).T @ (dst[use] - cx))
    y = (ref - cy) @ U @ V + cx
    metric = np.linalg.norm((y - dst)[~use], axis=1)
    q = cloud(d, j)
    polygon = cv2.convexHull(p[:, :2].astype("f"))
    from scipy.spatial import Delaunay

    b = q[(q[:, 2] > 700) & (q[:, 2] < 810)]
    b = b[Delaunay(polygon[:, 0]).find_simplex(b[:, :2]) >= 0]
    return dict(
        found=True,
        stamp=ts,
        uv=uv,
        xy_from_plane_mm=p[:, :2],
        plane_center_mm=p.mean(0),
        pnp_center_mm=pnp.mean(0),
        pitch_mm=[np.linalg.norm(du) / 8, np.linalg.norm(dv) / 5],
        axis_deviation_deg=np.rad2deg(np.arctan2(du[0], -du[1])),
        holdout27_px=pct(px),
        holdout27_relative_xy_mm=pct(metric),
        pnp_z_minus_plane_mm=np.median(pnp[:, 2] - design(pnp) @ plane),
        depth_at_board_minus_plane_mm=(
            np.median(b[:, 2] - design(b) @ plane) if len(b) > 50 else None
        ),
        depth_count=len(b),
    )


def assess_board(tag, folder, base):
    rows, meta = raw_burst(folder)
    if len(rows) < 3:
        raise ValueError("need 3 synchronized frames")
    m = build(SN, [v[:3] for v in rows])
    out = [analyze_board(r, base["plane"]) for r in rows]
    detected = [v for v in out if v["found"]]
    if len(detected) < 3:
        raise ValueError("not enough detections")
    centers = np.array([v["plane_center_mm"] for v in detected])
    if np.max(np.ptp(centers, axis=0)) > 3:
        raise ValueError("board moved")
    s = dict(
        valid=len(rows),
        detected=len(detected),
        all_frames=len(meta),
        pitch_xy_mm=np.median([v["pitch_mm"] for v in detected], 0),
        median_max_error_px=np.median([v["holdout27_px"]["max"] for v in detected]),
        median_p95_px=np.median([v["holdout27_px"]["p95"] for v in detected]),
        median_p95_mm=np.median(
            [v["holdout27_relative_xy_mm"]["p95"] for v in detected]
        ),
        center_mm=np.median(centers, 0),
        center_range_mm=np.ptp(centers, axis=0),
        plane_angle_deg=np.median([v["axis_deviation_deg"] for v in detected]),
        pnp_minus_depth_mm=np.median([v["pnp_z_minus_plane_mm"] for v in detected]),
        depth_board_offset_mm=np.median(
            [
                v["depth_at_board_minus_plane_mm"]
                for v in detected
                if v["depth_at_board_minus_plane_mm"] is not None
            ]
        ),
    )
    print(tag, s)
    save(
        ROOT / f"v014_board_{tag}.json",
        dict(summary=s, quality=meta, details=out, source=folder.name),
    )
    np.savez_compressed(ROOT / f"v014_scene{tag}.npz", **m)
    return s


def compare(ref, other):
    sx = ref["status"]
    sy = other["status"]
    clean = binary_erosion(sx == 1, iterations=2)
    shared = clean & (sy == 1)
    delta = other["z"] - ref["z"]
    return dict(
        same_support_cells=int(shared.sum()),
        surface_difference_mm=pct(delta[shared]),
        plane_test_mm=pct((other["z"] - ref["table"])[shared]),
        extra_table_cells=int(((sy == 1) & (sx == 0)).sum()),
        changed_or_inconsistent=int((clean & (sy != 1) & (sy != 0)).sum()),
    )


def run():
    r = frames("restore")
    pre = frames("pre1")
    t = time.perf_counter()
    m = build(SN, [v[:3] for v in r])
    elapsed = time.perf_counter() - t
    train = build(SN, [v[:3] for v in r[:4]])
    h = raster(cloud(r[4][1], r[4][2]))[1]
    area = binary_erosion(train["status"] == 1, iterations=2) & np.isfinite(h)
    other = build(SN, [v[:3] for v in pre])
    result = dict(
        serial=SN,
        version=VERSION,
        compute_s=elapsed,
        grid_mm=CELL,
        model=m["plane"],
        count={k: int((m["status"] == i).sum()) for i, k in enumerate(CODES)},
        holdout_depth_minus_plane_mm=pct((h - train["table"])[area]),
        holdout_depth_minus_grid_mm=pct((h - train["z"])[area]),
        previous_head_view=compare(m, other),
        previous_plane=other["plane"],
        motion=False,
    )
    print(result)
    save(ROOT / "v014_quality.json", result)
    np.savez_compressed(ROOT / "v014_table.npz", **m)
    return m


if __name__ == "__main__":
    base = run()
    for tag, folder in load(ROOT / "v014_inputs.json").items():
        assess_board(tag, S / folder, base)
