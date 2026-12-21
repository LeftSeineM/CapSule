"""One-time offline registration study from paired, static SDK snapshots."""

from concurrent.futures import ThreadPoolExecutor
import json
import numpy as np
import cv2
from post_review import ROOT, CAL, wrist_pose, read_bgr
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

GROUPS = (
    "全程测速",
    "全程续跑",
    "搭塔重跑",
    "搭塔续排",
    "搭塔准备",
    "搭塔准备同步续跑",
    "长板内移",
    "长板恢复",
    "长板撤离",
    "长板新腕姿",
)
PATTERN = (9, 6)


def corners(path, side):
    im = cv2.cvtColor(read_bgr(path), cv2.COLOR_BGR2GRAY)
    if side == "head":
        K = np.array(CAL["head_K"]).reshape(3, 3)
        im = cv2.undistort(im, K, np.array(CAL["head_D"]))
    else:
        model = CAL["wrist"][int(side == "right")]
        intrinsic = np.array(model["K"]).reshape(3, 3)
        K = intrinsic.copy()
        K[:2, :2] *= 0.72
        im = cv2.fisheye.undistortImage(im, intrinsic, np.asarray(model["D"]), Knew=K)
    ok, pts = cv2.findChessboardCornersSB(im, PATTERN)
    if not ok:
        return
    rays = np.c_[pts.reshape(-1, 2), np.ones(len(pts))] @ np.linalg.inv(K).T
    return rays


def process(item):
    prefix, joints = item
    views = {}
    for side in ("left", "right", "head"):
        if side == "head" and not views:
            return
        path = ROOT / f"{prefix}_{side}.jpg"
        if not path.exists():
            continue
        rays = corners(path, side)
        if rays is not None:
            views[side] = rays.tolist()
    if "head" in views:
        return dict(source=prefix, joints=joints, views=views)


def collect():
    frames = {}
    for group in GROUPS:
        log = ROOT / f"65_{group}_stages.jsonl"
        for line in log.read_text(encoding="utf-8-sig").splitlines():
            event = json.loads(line)
            if event["event"] == "capture" and event["name"] != "start":
                frames[f"65_{group}_{event['name']}"] = event["joints"]
    for p in ROOT.glob("65_*_preflight.json"):
        d = json.loads(p.read_bytes())
        if d.get("poses") and "right_arm_joint1" in d["poses"][-1]:
            frames[p.stem.removesuffix("_preflight")] = d["poses"][-1]
    cv2.setNumThreads(1)
    with ThreadPoolExecutor(max_workers=4) as pool:
        selected = [row for row in pool.map(process, frames.items()) if row]
    print("frames", len(frames), "detected", len(selected))
    (ROOT / "65_棋盘共视角点.json").write_text(
        json.dumps(selected, ensure_ascii=False), encoding="utf-8"
    )


def intersect(rays, origin, rotation):
    directions = np.asarray(rays) @ rotation.T
    return origin + directions * ((0.756 - origin[2]) / directions[:, 2, None])


def alignments(rows, side):
    for rec in rows:
        if side not in rec["views"]:
            continue
        target = intersect(
            rec["views"]["head"], CAL["head"], np.asarray(CAL["rotation"])
        )
        _, origin, rotation, _, _ = wrist_pose(rec["joints"], side)
        rays = np.asarray(rec["views"][side])
        expected = (target - origin) @ rotation
        norm = expected[:, :2] / expected[:, 2:]
        if np.linalg.norm(norm - rays[::-1, :2]) < np.linalg.norm(norm - rays[:, :2]):
            rays = rays[::-1]
        yield rec["source"], rays, expected, origin, rotation


def fit(rows):
    def loss(v):
        R = Rotation.from_rotvec(v[3:6]).as_matrix()
        local = np.array(
            [
                (expected - v[:3] - v[6:] @ rotation) @ R
                for _, _, expected, _, rotation in rows
            ]
        )
        planes = np.array([r[1][:, :2] for r in rows])
        return np.r_[
            ((local[:, :, :2] / local[:, :, 2:] - planes) * 200).ravel(), v * 100
        ]

    return least_squares(loss, np.zeros(9), loss="soft_l1", f_scale=1).x


def held_error(row, v):
    _, rays, expected, origin, rotation = row
    corrected = rays @ Rotation.from_rotvec(v[3:6]).as_matrix().T
    delta = intersect(corrected, origin + rotation @ v[:3] + v[6:], rotation) - (
        origin + expected @ rotation.T
    )
    return float(np.median(np.linalg.norm(delta[:, :2], axis=1)) * 1000)


def validate_registration():
    records = json.loads((ROOT / "65_棋盘共视角点.json").read_bytes())
    report = {}
    for side in ("left", "right"):
        pairs = list(alignments(records, side))
        scores = {}
        for group in ("搭塔重跑", "全程续跑", "长板", "搭塔准备", "搭塔续排"):
            train = [r for r in pairs if group not in r[0]]
            test = [r for r in pairs if group in r[0]]
            if not test:
                continue
            v = fit(train)
            scores[group] = dict(
                n=len(test),
                median_mm=float(np.median([held_error(r, v) for r in test])),
            )
        report[side] = dict(n=len(pairs), folds=scores)
    (ROOT / "65_配准分组复核.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf8"
    )
    print(report)


if __name__ == "__main__":
    collect()
    validate_registration()
