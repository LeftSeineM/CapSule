"""Recompute the Dec 19 close approach from packaged historical observations.
Run with Python in the project folder. No live mode. Prints JSON to stdout.
"""

import hashlib, json, sys, zipfile, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / ".tmp/cap_cv"))
from board65 import (
    CAL_SHA,
    VALIDATED_CAL,
    SIDES,
    head_reference,
    local_features,
    bind,
    registered,
    validate_joints,
    check,
)


def positions(s):
    names = [f"{side}_arm_joint{i}" for side in SIDES for i in range(1, 7)]
    names += [
        "left_arm_gripper",
        "right_arm_gripper",
        "lift_joint",
        "head_pitch_joint",
        "head_yaw_joint",
    ]
    return dict(
        zip(
            names,
            [
                *np.ravel(s["q"]),
                *s["grips"],
                s["lift_m"],
                s["head_pitch_rad"],
                s["head_yaw_rad"],
            ],
            strict=True,
        )
    )


def load_sample(z, row, key):
    path = row["files"][key].replace(chr(92), "/")
    raw = z.read("media/" + path)
    check(hashlib.sha256(raw).hexdigest() == row["sha"][key], "corrupt observation")
    return raw


def replay(path):
    check(CAL_SHA == VALIDATED_CAL, "calibration_changed")
    with zipfile.ZipFile(path) as z:
        rows = json.loads(z.read("demo.json"))
        check(len(rows) > 1, "empty replay")
        start = rows[0]
        check(0 <= start["head_depth_skew"] <= 0.15, "bad reference pair")
        validate_joints(positions(start["state"]))
        ref = head_reference(
            load_sample(z, start, "head"), load_sample(z, start, "depth")
        )
        rows_out = []
        anchors = {}
        previous = start["t"]
        for r in rows[1:]:
            check(
                0 < r["t"] - previous <= 120
                and r["skew"] is not None
                and 0 <= r["skew"] <= 0.15,
                "discontinuous replay",
            )
            previous = r["t"]
            j = positions(r["state"])
            validate_joints(j)
            packet = dict(
                id=r["id"],
                time_from_ref_s=r["t"] - start["t"],
                skew_s=r["skew"],
                arms={},
            )
            t0 = time.perf_counter()
            for side in SIDES:
                a = local_features(load_sample(z, r, side), j, side, ref)
                d = packet["arms"][side] = dict(image=a["fit"])
                try:
                    if side not in anchors:
                        anchors[side] = (r["id"], bind(a, ref))
                        d["map_status"] = "anchor_only"
                    else:
                        d["anchor"] = anchors[side][0]
                        d["map"] = registered(a, ref, anchors[side][1])
                        d["map_status"] = (
                            "observe_map"
                            if d["map"]["map_conflict"]
                            else "relative_section"
                        )
                except ValueError as exc:
                    d["map_status"] = str(exc)
                    if str(exc) == "pose_change":
                        anchors.pop(side, None)
            packet["compute_ms"] = (time.perf_counter() - t0) * 1000
            packet["paired_image"] = all(
                x["image"]["status"] == "image_only" for x in packet["arms"].values()
            )
            rows_out.append(packet)
    return dict(
        archive_only=True,
        identity_and_freshness_verified_live=False,
        motion_authorized=False,
        reference_id=start["id"],
        reference=ref,
        rows=rows_out,
    )


if __name__ == "__main__":
    out = replay(HERE / "65_定位_复现.zip")
    print(
        json.dumps(
            out, allow_nan=False, default=lambda x: np.asarray(x).tolist(), indent=1
        )
    )
