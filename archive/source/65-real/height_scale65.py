"""High-pose relative optical scale. Report displacement only; never infer zero clearance.
The 2026-12-19 profile has one validation pose and is not for contact control.
"""

from pathlib import Path
import json, hashlib
import numpy as np
import cv2
from scipy.spatial.transform import Rotation
from boardheight import estimate_robust, relative_height
from board65 import CAL_SHA, VALIDATED_CAL, SERIAL, SIDES, check, validate_joints
from robot import fk, CAL
from tower_perception import Wrist


def profile():
    root = Path(__file__).parent
    raw = (root / "65_纠偏_高位参数.json").read_bytes()
    check(
        hashlib.sha256(raw).hexdigest()
        == "490211666be31317eececd1d7b11792581f2a082c007e638cbd2d0e50d135e2a",
        "profile_changed",
    )
    p = json.loads(raw)
    check(
        p["serial"] == SERIAL and p["calibration_sha256"] == CAL_SHA == VALIDATED_CAL,
        "calibration_changed",
    )
    return p


def correct(side, records, *, serial, session):
    """Input is a sequence of (timestamp, joint positions, native jpg) from a single
    verified static observation burst. Report delta from the *calibration* low pose.
    No stale estimate is retained across calls.
    """
    result = dict(status="observe", motion_authorized=False, absolute_height_mm=None)
    try:
        check(serial == SERIAL and side in SIDES and session, "wrong_device")
        record = profile()["sides"][side]
        i = SIDES.index(side)
        ref = record["ref"]
        check(len(records) >= 3, "insufficient_burst")
        stamps = [v[0] for v in records]
        check(
            np.isfinite(stamps).all()
            and min(np.diff(stamps)) > 0
            and np.ptp(stamps) < 3,
            "burst_timing",
        )
        origin, rot = fk(i, np.asarray(record["q"]))
        hashes = set()
        samples = []
        poses = []
        dx = da = dg = 0.0
        for _, j, raw in records:
            validate_joints(j)
            hashes.add(hashlib.sha256(raw).digest())
            q = np.array([j[f"{side}_arm_joint{k}"] for k in range(1, 7)])
            pos, r = fk(i, q)
            poses.append(pos)
            dx = max(dx, float(np.linalg.norm((pos - origin)[:2]) * 1000))
            da = max(da, float(np.rad2deg(Rotation.from_matrix(rot.T @ r).magnitude())))
            dg = max(dg, abs(j[side + "_arm_gripper"] - record["opening"]))
            check(dx < 4 and da < 2 and dg < 0.015, "outside_calibrated_pose")
            im = cv2.imdecode(np.frombuffer(raw, np.uint8), 1)
            check(im is not None, "missing_wrist")
            w = Wrist((im, j), side)
            samples.append(estimate_robust(im, w.k, w.dist, w.rot[2]))
        check(
            len(hashes) == len(records)
            and np.linalg.norm(np.ptp(poses, axis=0)) < 0.001,
            "not_distinct_or_moving",
        )
        final = relative_height(ref, side, ref["signature"], samples, dx, da, dg)
        return dict(
            result,
            **final,
            status="relative_only",
            raw_change_mm=float(
                np.median([m["height_mm"] for m in samples]) - ref["lo"]
            ),
            scale=ref["scale"],
            origin="1219_h1",
            session=session,
        )
    except (
        KeyError,
        TypeError,
        IndexError,
        ValueError,
        OSError,
        cv2.error,
        np.linalg.LinAlgError,
    ) as exc:
        return dict(result, reason=str(exc))
