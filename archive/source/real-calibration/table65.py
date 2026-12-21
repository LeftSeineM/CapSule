"""Offline EX001 65 worktable. No SDK connection, command or safety clearance.
Coordinates in chassis_base_link mm, X forward, Y left, Z up. NumPy only.
Call build on a fresh stationary burst, never reuse an old scene for motion.
"""

from pathlib import Path
import numpy as np
import argparse, json, hashlib, warnings

SN = "CONFIGURE_DEVICE_SERIAL"
VERSION = "v014.1"
ORIGIN = (350.0, -600.0)
CELL = 5.0
SHAPE = (120, 240)
CODES = ("unknown", "table", "raised", "below", "mixed", "occluded")
X, Y = np.meshgrid(
    ORIGIN[0] + CELL * (np.arange(SHAPE[0]) + 0.5),
    ORIGIN[1] + CELL * (np.arange(SHAPE[1]) + 0.5),
    indexing="ij",
)


def optics(j, color=False):
    pitch, yaw, lift = (
        float(j[k]) for k in ("head_pitch_joint", "head_yaw_joint", "lift_joint")
    )
    if not np.isfinite([pitch, yaw, lift]).all() or not (
        0.49 <= lift <= 0.55 and 0.15 <= pitch <= 0.40 and abs(yaw) < 0.36
    ):
        raise ValueError("unreviewed camera pose")
    p = np.array([121.0, 0.0, 796.5 + 1000 * lift])
    offset = np.array(
        [163.72827784, 0, 1371.32811279]
        if color
        else [162.15869329, 12.33, 1372.39881553]
    ) - [121.0, 0.0, 1296.5]
    a, b = np.cos(pitch), np.sin(pitch)
    c, d = np.cos(yaw), np.sin(yaw)
    rot = np.array([[c, -d, 0], [d, c, 0], [0, 0, 1.0]]) @ np.array(
        [[a, 0, b], [0, 1, 0], [-b, 0, a]]
    )
    B = np.array(
        [
            [0, -0.5635277561229738, 0.8260971299302564],
            [-1, 0, 0],
            [0, -0.8260971299302564, -0.5635277561229738],
        ]
    )
    return p + rot @ offset, rot @ B


def cloud(depth, j):
    if depth.shape != (400, 640) or depth.dtype != np.uint16:
        raise ValueError("expected native 640x400 uint16 optical depth in mm")
    o, R = optics(j)
    v, u = np.nonzero(depth)
    z = depth[v, u].astype(float)
    q = (
        np.c_[
            (u - 318.376708984375) / 307.0269470214844,
            (v - 195.9783172607422) / 307.0269470214844,
            np.ones(len(v)),
        ]
        * z[:, None]
    ) @ R.T + o
    return q[(q[:, 0] >= 350) & (q[:, 0] < 950) & (abs(q[:, 1]) < 600)]


def design(xy):
    return np.c_[(xy[:, 0] - 600) / 100, xy[:, 1] / 100, np.ones(len(xy))]


def robust(q):
    # RANSAC on equal-area cells. Reject sparse footprints and non-table planes.
    q = q[(q[:, 2] > 660) & (q[:, 2] < 850)]
    cells = ((q[:, 0] - 350) // 30).astype(int) * 100 + ((q[:, 1] + 600) // 30).astype(
        int
    )
    order = np.argsort(cells)
    bins = np.split(order, 1 + np.flatnonzero(np.diff(cells[order])))
    pts = np.array([np.median(q[ix], axis=0) for ix in bins if len(ix) >= 18])
    if len(pts) < 120:
        raise ValueError("insufficient area")
    A = design(pts)
    z = pts[:, 2]
    best = 0
    model = None
    for i in np.random.default_rng(65).integers(0, len(z), size=(240, 3)):
        if abs(np.linalg.det(A[i])) < 0.5:
            continue
        c = np.linalg.solve(A[i], z[i])
        if np.linalg.norm(c[:2]) > 4:
            continue
        k = np.count_nonzero(abs(A @ c - z) < 4)
        if k > best:
            best = k
            model = c
    if best < max(90, 0.45 * len(z)):
        raise ValueError("no dominant tabletop")
    for _ in range(4):
        take = abs(A @ model - z) < 4
        model = np.linalg.lstsq(A[take], z[take], rcond=None)[0]
    if min(np.ptp(pts[take, :2], axis=0)) < 320 or not 735 < model[2] < 770:
        raise ValueError("check scene and lift")
    return model, len(pts), int(take.sum())


def med(a, axis=0):
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        return np.nanmedian(a, axis=axis)


def raster(q):
    xy = ((q[:, :2] - ORIGIN) / CELL).astype(int)
    ids = xy[:, 0] * SHAPE[1] + xy[:, 1]
    z = q[:, 2]
    valid = (z > 450) & (z < 1450)
    z = z[valid]
    ids = ids[valid]
    p = np.lexsort((z, ids))
    idx, start, n = np.unique(ids[p], return_index=True, return_counts=True)
    out = np.full((3, np.prod(SHAPE)), np.nan)
    for row, f in enumerate([0.1, 0.5, 0.9]):
        out[row, idx] = z[p[start + np.rint((n - 1) * f).astype(int)]]
    return out.reshape((3, *SHAPE))


def build(serial, frames):
    """frames = [(device_time_seconds, native_depth_mm, joint_position_dict), ...]."""
    if serial != SN or len(frames) < 3:
        raise ValueError("serial or burst")
    t = np.array([v[0] for v in frames], float)
    if not np.isfinite(t).all() or np.any(np.diff(t) <= 0) or np.ptp(t) > 3:
        raise ValueError("clock or duration")
    keys = ["lift_joint", "head_pitch_joint", "head_yaw_joint"] + [
        s + "_arm_joint" + str(i) for s in ("left", "right") for i in range(1, 7)
    ]
    state = np.array([[j[k] for k in keys] for _, d, j in frames])
    if (
        not np.isfinite(state).all()
        or np.ptp(state[:, 0]) > 0.001
        or np.max(np.ptp(state[:, 1:3], 0)) > 0.003
        or np.max(np.ptp(state[:, 3:], 0)) > 0.005
    ):
        raise ValueError("not stationary")
    qq = [cloud(d, j) for _, d, j in frames]
    fits = [robust(q) for q in qq]
    models = np.array([s[0] for s in fits])
    p = np.median(models, axis=0)
    if np.ptp(models[:, 2]) > 3 or np.max(np.ptp(models[:, :2], axis=0)) > 1.2:
        raise ValueError("inconsistent surface")
    table = p[2] + p[0] * (X - 600) / 100 + p[1] * Y / 100
    raw = np.array([raster(q) for q in qq])
    a = raw[:, 1]
    z = med(a)
    mad = 1.4826 * med(abs(a - z))
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        high = np.nanmax(raw[:, 2], axis=0)
        low = np.nanmin(raw[:, 0], axis=0)
    count = np.sum(np.isfinite(a), 0)
    dz = z - table
    flags = np.zeros(SHAPE, np.uint8)
    enough = count >= max(2, int(np.ceil(len(t) * 0.6)))
    flags[enough] = 1
    flags[enough & (dz > 6)] = 2
    flags[enough & (dz < -6)] = 3
    flags[
        enough & ((high - low > 11) | (mad > 3) | ((high - table > 8) & (dz <= 6)))
    ] = 4
    flags[(high - table > 105)] = 5
    return dict(
        version=np.array(VERSION),
        serial=np.array(serial),
        device_times=t,
        pose=state,
        plane=p,
        planes=models,
        coverage=np.array([v[1:] for v in fits]),
        status=flags,
        table=table,
        z=z,
        delta=dz,
        high=high,
        mad=mad,
        n=count,
        origin_mm=np.array(ORIGIN),
        cell_mm=np.array(CELL),
        x=X,
        y=Y,
    )


def read(path):
    with np.load(path, allow_pickle=False) as f:
        out = dict(f)
    if (
        str(out["serial"]) != SN
        or str(out["version"]) != VERSION
        or out["status"].shape != SHAPE
        or not np.isfinite(out["plane"]).all()
    ):
        raise ValueError("wrong map")
    return out


def query(m, x_mm, y_mm, radius_mm=0):
    if str(m["serial"]) != SN or str(m["version"]) != VERSION:
        raise ValueError("identity")
    x, y, r = map(float, [x_mm, y_mm, radius_mm])
    if not np.isfinite([x, y, r]).all() or r < 0:
        raise ValueError("invalid coordinates")
    if x - r < 350 or x + r >= 950 or y - r < -600 or y + r >= 600:
        raise ValueError("outside grid")
    i, j = np.floor(([x, y] - np.array(ORIGIN)) / CELL).astype(int)
    patch = (
        np.maximum(abs(X - x) - CELL / 2, 0) ** 2
        + np.maximum(abs(Y - y) - CELL / 2, 0) ** 2
        <= r * r
    )
    if r == 0:
        patch[:] = False
        patch[i, j] = True
    flags = m["status"][patch]
    k = int(m["status"][i, j])
    valid = np.isin(flags, [1, 2])
    good = bool(valid.all())
    p = m["plane"]
    normal = np.r_[-p[:2] / 100, 1.0]
    normal /= np.linalg.norm(normal)

    def val(a):
        return float(a) if np.isfinite(a) else None

    return dict(
        frame="chassis_base_link",
        xy_mm=[x, y],
        radius_mm=r,
        cell_center_mm=[float(X[i, j]), float(Y[i, j])],
        status=CODES[k],
        plane_z_mm=val(design(np.array([[x, y]]))[0] @ p),
        normal=normal.tolist(),
        surface_z_mm=val(m["z"][i, j]) if k in (1, 2) else None,
        surface_above_plane_mm=val(m["delta"][i, j]) if k in (1, 2) else None,
        repeat_mad_sigma_mm=val(m["mad"][i, j]) if k in (1, 2) else None,
        used_frames=int(m["n"][i, j]),
        sample_time_s=float(m["device_times"][-1]),
        patch_counts={v: int(sum(flags == u)) for u, v in enumerate(CODES)},
        patch_complete=good,
        patch_peak_observed_mm=val(np.max(m["high"][patch])) if good else None,
        patch_table_only=bool((flags == 1).all()),
        absolute_accuracy_mm=None,
        authorized_motion=False,
    )


def pixel_xy(m, u, v, above_mm=0.0):
    """Intersect a head RGB pixel with the support plane or supplied parallel plane.
    The z offset is vertical, not range. Does not infer unknown objects or authorize motion.
    """
    if str(m["serial"]) != SN or str(m["version"]) != VERSION:
        raise ValueError("wrong map")
    if not np.isfinite([u, v, above_mm]).all() or not (
        0 <= u < 1280 and 0 <= v < 720 and 0 <= above_mm <= 100
    ):
        raise ValueError("pixel or height")
    pitch = np.median(m["pose"], axis=0)
    o, R = optics(
        dict(lift_joint=pitch[0], head_pitch_joint=pitch[1], head_yaw_joint=pitch[2]),
        True,
    )
    x0 = (u - 641.63134765625) / 718.6669921875
    y0 = (v - 361.9714660644531) / 718.626708984375
    x, y = x0, y0
    k1, k2, p1, p2 = -0.01539384, 0.00252994, -0.00031832, -0.00030787
    for i in range(8):
        rr = x * x + y * y
        rad = 1 + k1 * rr + k2 * rr**2
        x, y = (x0 - 2 * p1 * x * y - p2 * (rr + 2 * x * x)) / rad, (
            y0 - 2 * p2 * x * y - p1 * (rr + 2 * y * y)
        ) / rad
    ray = R @ np.array([x, y, 1.0])
    a, b, c = m["plane"]
    n = np.array([-a / 100, -b / 100, 1.0])
    if n @ ray >= -1e-5:
        raise ValueError("no intersection")
    xyz = o + ray * ((c - 6 * a + above_mm - o @ n) / (n @ ray))
    return dict(
        xyz_mm=xyz.tolist(),
        assumed_height_mm=float(above_mm),
        local_evidence=query(m, *xyz[:2]),
        motion=False,
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("map", type=Path)
    ap.add_argument("x", type=float)
    ap.add_argument("y", type=float)
    ap.add_argument("--radius", type=float, default=0)
    a = ap.parse_args()
    print(json.dumps(query(read(a.map), a.x, a.y, a.radius), indent=2, allow_nan=False))
