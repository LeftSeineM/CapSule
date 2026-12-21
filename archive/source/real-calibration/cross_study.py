"""Frozen scene, nominal-size anchor planes. No arm kinematics used in local PnP."""

from datasets import *
from scipy.optimize import least_squares
from itertools import combinations
from threadpoolctl import threadpool_limits
from tower_support import board_surface
from scipy.spatial.transform import Rotation as Rot

CROSS = T / "65_1219交叉测高_证据.zip"
VIEWS = ["view1", "view2", "view3"]
K, D = lens("left")


def scene():
    with zipfile.ZipFile(CROSS) as z:
        ref = json.loads(z.read("reference.json"))
    return ref


def landmarks():
    data = load(ROOT / "landmarks.json")

    def one(key):
        a = data[key]
        uv = np.stack([v[1:] for v in a.values()])
        h = scene()["floor"] + np.array([v[0] for v in a.values()]) * 0.001
        h = np.where(
            np.array([v[0] == 20 for v in a.values()]), scene()["board"]["center"][2], h
        )
        rays = rays_from_pixels(uv[:, 0], K0, D0, False)
        xyz = np.array([head.plane(p, [0, 0, 1], [0, 0, z]) for p, z in zip(rays, h)])
        return xyz, uv

    return one("train"), one("test")


def calibrate(xyz, uv):
    rays = rays_from_pixels(uv, K, D, True)
    ok, r, t = cv2.solvePnP(
        xyz, rays[:, :2].copy(), np.eye(3), None, flags=cv2.SOLVEPNP_SQPNP
    )
    if not ok:
        raise ValueError("no pose")

    def pose(x):
        R = Rot.from_rotvec(x[:3]).as_matrix().T
        return Pose(-R @ x[3:], R)

    def cost(x):
        return (native_pixels(pose(x), xyz) - uv).ravel()

    ls = least_squares(
        cost, np.r_[r.ravel(), t.ravel()], loss="soft_l1", f_scale=1.5, max_nfev=100
    )
    return pose(ls.x), np.linalg.svd(ls.jac, compute_uv=False)


def px(p, xyz, uv):
    return np.linalg.norm(native_pixels(p, xyz) - uv, axis=1)


def run():
    (x, u), (y, v) = landmarks()
    m = load(T / "65_1219交叉测高_回执.json")["manual_pixels"]
    result = {}
    cams = {}
    for i, k in enumerate(VIEWS, 1):
        r, f = list(captures(k))[-1]
        pre = wrist(r["state"]["positions"])
        new, sv = calibrate(x, u[:, i])
        cams[k] = [pre, new]
        z0 = px(pre, y, v[:, i])
        z1 = px(new, y, v[:, i])
        print(
            k,
            "origin",
            np.round(new.origin, 3),
            "dt mm",
            np.round((new.origin - pre.origin) * 1000, 1),
            "fit",
            np.round(px(new, x, u[:, i]), 1),
            "test",
            np.round(z0, 1),
            np.round(z1, 1),
        )
        result[k] = dict(
            origin=new.origin,
            R=new.R,
            sv=sv,
            prior=pre.origin,
            fit_px=px(new, x, u[:, i]),
            test_before=z0,
            test_after=z1,
        )
    for key, measures in [
        ("knots", dict(zip(["head"] + VIEWS, v.transpose(1, 0, 2)))),
        ("tips", m),
    ]:
        result[key] = []
        for i, j in combinations(VIEWS, 2):
            for config in (0, 1):
                a, b = cams[i][config], cams[j][config]
                xyz, ok, ang, miss = triangulate(
                    a,
                    rays_from_pixels(measures[i], K, D, True),
                    b,
                    rays_from_pixels(measures[j], K, D, True),
                    min_angle_deg=3,
                    max_miss=0.15,
                )
                if not ok.all():
                    continue
                error = np.linalg.norm(head_pixels(xyz) - measures["head"], axis=1)
                print(
                    key,
                    i,
                    j,
                    config,
                    "miss",
                    np.round(miss * 1000, 2),
                    "reproj",
                    error.round(1),
                    "zrel",
                    np.round((xyz[:, 2] - scene()["board"]["center"][2]) * 1000, 1),
                )
                result[key].append(
                    dict(
                        pair=[i, j],
                        condition=["factory", "scene"][config],
                        reprojection_px=error,
                        angle_deg=ang,
                        miss_mm=miss * 1000,
                        z_relative_mm=(xyz[:, 2] - scene()["board"]["center"][2])
                        * 1000,
                        diagnostic_only=True,
                    )
                )
    return result


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        save(ROOT / "cross_results.json", run())
