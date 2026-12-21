"""Read-only local geometry for EX001. All camera->base poses in metres.
Never grants motion. A local registration is valid only at the observed pose.
"""

from dataclasses import dataclass
import numpy as np
import cv2
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def unit(a):
    a = np.asarray(a, float)
    n = np.linalg.norm(a, axis=-1, keepdims=True)
    if not np.all(np.isfinite(n)) or not np.all(np.isfinite(a)) or (n < 1e-10).any():
        raise ValueError("invalid vector")
    return a / n


@dataclass(frozen=True)
class Pose:
    origin: np.ndarray
    R: np.ndarray

    def __post_init__(self):
        o = np.asarray(self.origin, float)
        r = np.asarray(self.R, float)
        if (
            o.shape != (3,)
            or r.shape != (3, 3)
            or not np.isfinite(o).all()
            or not np.allclose(r.T @ r, np.eye(3), atol=1e-5)
            or np.linalg.det(r) < 0.99999
        ):
            raise ValueError("invalid camera transform")
        object.__setattr__(self, "origin", o.copy())
        object.__setattr__(self, "R", r.copy())

    def world(self, rays):
        return unit(np.asarray(rays) @ self.R.T)

    def local(self, xyz):
        return (np.asarray(xyz) - self.origin) @ self.R

    def project(self, xyz):
        x = self.local(xyz)
        if not np.isfinite(x).all() or (x[..., 2] <= 0).any():
            raise ValueError("behind camera")
        return x[..., :2] / x[..., 2:]

    def plane(self, rays, normal, point):
        n = unit(normal)
        r = self.world(rays)
        den = r @ n
        if (abs(den) < 0.08).any():
            raise ValueError("grazing ray")
        depth = ((np.asarray(point) - self.origin) @ n) / den
        if (depth <= 0).any() or not np.isfinite(depth).all():
            raise ValueError("behind plane")
        return self.origin + r * depth[..., None]

    def updated(self, delta):
        return Pose(
            self.origin + self.R @ delta[:3],
            self.R @ Rotation.from_rotvec(delta[3:6]).as_matrix(),
        )


def rays_from_pixels(uv, K, D, fisheye):
    uv = np.asarray(uv, np.float64).reshape(-1, 1, 2)
    k = np.asarray(K).reshape(3, 3)
    if (
        not len(uv)
        or not np.isfinite(uv).all()
        or min(k[0, 0], k[1, 1]) <= 0
        or not np.isfinite(k).all()
        or not np.isfinite(D).all()
    ):
        raise ValueError("invalid camera input")
    func = cv2.fisheye.undistortPoints if fisheye else cv2.undistortPoints
    xy = func(uv, np.array(K, float).reshape(3, 3), np.asarray(D, float)).reshape(-1, 2)
    if not np.all(np.isfinite(xy)) or (abs(xy) > 20).any():
        raise ValueError("bad inverse projection")
    return np.c_[xy, np.ones(len(xy))]


def triangulate(a, ar, b, br, min_angle_deg=6, max_miss=0.005):
    """Correspondences required. Reject parallel, divergent and high-miss rays."""
    if not 0 < min_angle_deg < 90 or not np.isfinite(max_miss) or max_miss <= 0:
        raise ValueError("invalid tolerance")
    r = a.world(ar)
    s = b.world(br)
    if r.shape != s.shape or r.ndim != 2 or r.shape[1] != 3:
        raise ValueError("ray pairs")
    d = b.origin - a.origin
    cosine = np.sum(r * s, axis=1).clip(-1, 1)
    angle = np.rad2deg(np.arccos(abs(cosine)))
    den = np.maximum(1 - cosine**2, 1e-15)
    u = (r @ d - cosine * (s @ d)) / den
    v = (cosine * (r @ d) - s @ d) / den
    p = a.origin + u[:, None] * r
    q = b.origin + v[:, None] * s
    miss = np.linalg.norm(p - q, axis=1)
    ok = (angle >= min_angle_deg) & (miss < max_miss) & (u > 0) & (v > 0)
    return np.where(ok[:, None], (p + q) * 0.5, np.nan), ok, angle, miss


def fit_plane(depth, K, pose, center, radius=0.12):
    """Native depth is optical z in mm. Fit a robust plane from local, valid points."""
    if depth.dtype != np.uint16 or depth.ndim != 2:
        raise ValueError("require uint16 depth")
    intr = np.asarray(K).reshape(3, 3)
    y, x = np.nonzero((depth > 200) & (depth < 2000))
    rays = np.stack(
        [(x - intr[0, 2]) / intr[0, 0], (y - intr[1, 2]) / intr[1, 1], np.ones(len(x))],
        axis=1,
    )
    points = pose.origin + (rays * (depth[y, x] * 0.001)[:, None]) @ pose.R.T
    valid = (np.linalg.norm(points[:, :2] - center[:2], axis=1) < radius) & (
        abs(points[:, 2] - center[2]) < 0.015
    )
    a = points[valid]
    if len(a) < 160:
        raise ValueError("insufficient depth")
    for _ in range(4):
        mid = a.mean(0)
        val, basis = np.linalg.eigh(np.cov(a.T))
        n = basis[:, 0] * np.sign(basis[2, 0])
        if n[2] < 0.98 or val[1] < 0.00015:
            raise ValueError("bad local plane")
        err = (a - mid) @ n
        a = a[abs(err) < max(0.003, 3.5 * np.median(abs(err)))]
        if len(a) < 160:
            raise ValueError("poor depth support")
    return n, mid, len(a), np.median(abs(err))


def solve_local_pose(xyz, rays, prior):
    """Local planar registration. Use multiple planar solutions and check cheirality."""
    rays = np.asarray(rays, float)
    if (
        rays.ndim != 2
        or rays.shape[1] != 3
        or not np.isfinite(rays).all()
        or np.any(rays[:, 2] <= 0)
    ):
        raise ValueError("invalid rays")
    xyz = np.asarray(xyz, np.float64)
    xy = np.ascontiguousarray(rays[:, :2] / rays[:, 2:])
    if (
        len(xyz) < 8
        or xyz.shape != (len(xy), 3)
        or not np.isfinite(xyz).all()
        or not np.isfinite(xy).all()
    ):
        raise ValueError("bad correspondences")
    sv = np.linalg.svd(xyz - xyz.mean(0), compute_uv=False)
    if sv[1] < 0.03 or sv[2] > 0.0001:
        raise ValueError("require spread planar points")
    if np.linalg.svd(xy - xy.mean(0), compute_uv=False)[1] < 0.01:
        raise ValueError("degenerate image")
    ok, rs, ts, _ = cv2.solvePnPGeneric(
        xyz, xy, np.eye(3), None, flags=cv2.SOLVEPNP_IPPE
    )
    if not ok:
        raise ValueError("pose fit failed")
    fits = []
    for rv, t in zip(rs, ts):
        if not np.isfinite(rv).all() or not np.isfinite(t).all():
            continue

        def residual(x):
            loc = xyz @ Rotation.from_rotvec(x[:3]).as_matrix().T + x[3:]
            return (loc[:, :2] / np.maximum(loc[:, 2:], 0.01) - xy).ravel()

        x = least_squares(
            residual,
            np.r_[rv.ravel(), t.ravel()],
            loss="soft_l1",
            f_scale=0.002,
            max_nfev=60,
        ).x
        R = Rotation.from_rotvec(x[:3]).as_matrix().T
        cam = Pose(-R @ x[3:], R)
        error = np.median(np.linalg.norm(residual(x).reshape(-1, 2), axis=1))
        drift = np.linalg.norm(cam.origin - prior.origin)
        turn = Rotation.from_matrix(prior.R.T @ R).magnitude()
        if (
            np.min(cam.local(xyz)[:, 2]) > 0.04
            and drift < 0.12
            and turn < 0.35
            and error < 0.02
        ):
            fits.append((error, cam))
    if not fits:
        raise ValueError("no consistent pose")
    fits.sort(key=lambda pair: pair[0])
    if (
        len(fits) > 1
        and fits[1][0] < fits[0][0] * 1.1 + 0.00005
        and np.linalg.norm(fits[0][1].origin - fits[1][1].origin) > 0.008
    ):
        raise ValueError("ambiguous pose")
    return fits[0][1]


def summary(x):
    x = np.asarray(x, float)
    if x.size == 0:
        return {"n": 0}
    if not np.isfinite(x).all():
        raise ValueError("nonfinite metric")
    return dict(
        n=len(x),
        median=float(np.median(x)),
        mae=float(np.mean(abs(x))),
        p95=float(np.percentile(abs(x), 95)),
        maximum=float(max(abs(x))),
    )
