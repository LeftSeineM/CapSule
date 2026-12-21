"""Offline visibility screening of non-contact, empty, closed-wrist observation changes."""

from datasets import *
from replay_localization65 import positions
from markerless import initial_scene, vertices
from markerless_station import camera_J, spectrum
from robot import LIMIT
from scipy.spatial.transform import Rotation
from tower_perception import Wrist
from tower_support import board_surface
from time import perf_counter

S = ROOT.parents[1] / ".tmp/height65_dec19"


def burst(path):
    r = load(path / "records.json")["records"]
    out = []
    for v in r:
        if "state" not in v or not v.get("frames"):
            continue
        f = {k: (path / m["file"]).read_bytes() for k, m in v["frames"].items()}
        assert all(
            hashlib.sha256(raw).hexdigest() == v["frames"][k]["sha256"]
            for k, raw in f.items()
        )
        assert all(m["source"] == "sdk" for m in v["frames"].values())
        assert (
            not v["errors"]
            and np.ptp([a["stamp_s"] for a in v["frames"].values()]) <= 0.15
        )
        out.append((v, f))
    if (
        len(out) < 3
        or np.max(np.ptp([v["state"]["q"] for v, _ in out], axis=0)) > 0.005
    ):
        raise ValueError("insufficient stationary series")
    return out


def scene_for(pkt, imgs):
    objects = initial_scene(pkt, imgs)
    if sorted(o["kind"] for o in objects.values()) != [
        "cap",
        "long",
        "post",
        "post",
        "post",
        "post",
        "short",
    ]:
        raise ValueError("incomplete reference")
    return objects


def score(q, side, scene, baseline):
    idx = ("left", "right").index(side)
    j = positions(
        dict(q=q, grips=[0, 0], lift_m=0.5, head_pitch_rad=0.179474, head_yaw_rad=0.0)
    )
    cam = wrist(j, side)
    blocks = []
    seen = []
    target = 0
    uvs = []
    for key, ob in scene.items():
        pts = vertices(ob)
        if np.min(cam.local(pts)[:, 2]) < 0.05:
            continue
        uv = native_pixels(cam, pts, side)
        x, y = uv.T
        good = (
            (x >= 35)
            & (x < 605)
            & (y > 30)
            & (y < 440)
            & ((y < 245) | ((abs(x - 320) > 145) & (y < 345)))
        )
        if ob["kind"] == "long":
            target = int(good.sum())
            continue
        if good.sum() >= 3:
            blocks.extend(pts[good])
            seen.append(key)
            uvs.extend(uv[good])
    n = len(seen)
    gain = 0
    area = 0
    if len(blocks) > 3:
        J = camera_J(cam, np.asarray(blocks), side)
        gain = np.linalg.slogdet(np.eye(6) + (J.T @ J) / 9)[1] / 2
        area = cv2.contourArea(cv2.convexHull(np.float32(uvs))) / (640 * 480)
    sv = spectrum(q[idx])[-1] if idx == 0 else singular_right(q[idx])
    effort = np.linalg.norm(q[idx] - baseline[idx])
    return dict(
        anchors=seen,
        visible_target_vertices=target,
        area_fraction=area,
        information=gain,
        min_singular=sv,
        travel_rad=effort,
        utility=(n + target * 0.15 + area * 10 + gain * 0.15) / (1 + effort),
    )


def singular_right(q):
    x, R = fk(1, q)
    J = []
    for d in np.eye(6) * 1e-5:
        y, S = fk(1, q + d)
        J.append(np.r_[(y - x) / 0.3, Rotation.from_matrix(R.T @ S).as_rotvec()] / 1e-5)
    return float(np.linalg.svd(J, compute_uv=False)[-1])


def candidates(pkt, images, side):
    scene = scene_for(pkt, images)
    st = pkt["state"]
    q = np.reshape(st["q"], (2, 6))
    idx = ("left", "right").index(side)
    values = []
    for pitch in [0.0, 0.06, 0.12, 0.18]:
        for yaw in [0.0, 0.08, 0.14]:
            goal = q.copy()
            goal[idx, 3] += pitch
            goal[idx, 4] += yaw * (1 if idx else -1)
            if np.linalg.norm(goal[idx] - q[idx]) > 0.2:
                continue
            v = score(goal, side, scene, q)
            v.update(
                modification=[pitch, yaw],
                tcp_change_mm=(fk(idx, goal[idx])[0] - fk(idx, q[idx])[0]) * 1000,
                path=np.stack([q, goal]),
            )
            values.append(v)
    return sorted(values, key=lambda x: -x["utility"])


if __name__ == "__main__":
    from v002_eval import Series

    obs = Series().measurements("fixed")
    for s in ("right", "left"):
        a = candidates(*obs[-1], s)
        for x in a:
            print(
                s,
                x["modification"],
                round(x["utility"], 2),
                x["anchors"],
                x["visible_target_vertices"],
                np.round(x["tcp_change_mm"], 1),
                round(x["min_singular"], 4),
            )
