"""Read finalized files only. No transport dependencies."""

from pathlib import Path
import sys, json, hashlib, zipfile
import numpy as np

ROOT = Path(__file__).resolve().parent
W = ROOT.parents[1]
T = W / "成果展示" / "Isaac_EX001搭塔"
S85 = W / "成果展示" / "桌面主动扫描-85号"
S65 = W / "成果展示" / "桌面主动扫描-65号"
sys.path[:0] = [str(W / ".tmp/cap_cv"), str(T)]
import cv2
from robot import CAL, fk
from replay_grasp import wrist_pose
from localize65 import Pose, triangulate, rays_from_pixels as _unproject
from scipy.spatial.transform import Rotation
from align_multiview import head_pixels
from tower_support import decode_depth


def load(path):
    return json.loads(path.read_bytes())


def save(path, v):
    path.write_text(
        json.dumps(
            v,
            ensure_ascii=False,
            indent=1,
            allow_nan=False,
            default=lambda a: np.asarray(a).tolist(),
        ),
        encoding="utf8",
    )


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def rgb(raw):
    return cv2.imdecode(np.frombuffer(raw, np.uint8), 1)


head = Pose(CAL["head"], CAL["rotation"])
K0 = np.array(CAL["head_K"]).reshape(3, 3)
D0 = np.array(CAL["head_D"])


def lens(side):
    m = CAL["wrist"][int(side == "right")]
    return np.array(m["K"]).reshape(3, 3), np.array(m["D"])


def native_pixels(pose, xyz, side="left"):
    if side == "head":
        return head_pixels(xyz)
    u = pose.local(xyz)
    if np.min(u[:, 2]) <= 0:
        raise ValueError("behind camera")
    return cv2.fisheye.projectPoints(
        u.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), *lens(side)
    )[0].reshape(-1, 2)


def wrist(j, side="left"):
    return Pose(*wrist_pose(j, side)[1:3])


def captures(name):
    with zipfile.ZipFile(T / "65_1219交叉测高_证据.zip") as z:
        for r in json.loads(z.read(name + "/records.json"))["records"]:
            f = {k: z.read(name + "/" + v["file"]) for k, v in r["frames"].items()}
            for k, v in f.items():
                if hashlib.sha256(v).hexdigest() != r["frames"][k]["sha256"]:
                    raise ValueError("bad frame")
            yield r, f


def metrics(errors, seed=1219):
    a = np.array(errors, float)
    if a.size == 0:
        return None
    if not np.isfinite(a).all():
        raise ValueError("missing measurement")
    medians = np.median(
        np.random.default_rng(seed).choice(a, size=(2000, len(a))), axis=1
    )
    return dict(
        n=len(a),
        mean=a.mean(),
        median=np.median(a),
        rmse=np.sqrt(np.mean(a * a)),
        p95=np.quantile(a, 0.95),
        maximum=a.max(),
        median_bootstrap_95=(
            np.quantile(medians, [0.025, 0.975]) if len(a) >= 5 else None
        ),
    )


def rays_from_pixels(uv, intrinsic, distortion, fisheye):
    # OpenCV 5.1 fisheye can misread a strided Nx1x2 float view.
    return _unproject(
        np.ascontiguousarray(uv, dtype=np.float64), intrinsic, distortion, fisheye
    )
