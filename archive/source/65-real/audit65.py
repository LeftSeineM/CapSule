"""Recompute the 180 scenes from the archive, including rejections.
No extraction of scripts, live connection or data writes.
"""

import json, hashlib, zipfile
import numpy as np
from replay_localization65 import HERE, positions
from board65 import (
    SIDES,
    head_reference,
    validate_surface,
    local_features,
    registered,
    bind,
    normal,
    check,
    decode_depth,
    board_surface,
)
from localize65 import Pose, summary


def audit(path):
    with zipfile.ZipFile(path) as z:
        meta = json.loads(z.read("SHA256.json"))
        for f, sha in meta["internal_sha256"].items():
            check(hashlib.sha256(z.read(f)).hexdigest() == sha, "archive SHA mismatch")

        def raw(r, k):
            return z.read("media/" + r["files"][k].replace(chr(92), "/"))

        refs = [
            head_reference(raw(r, "head"), raw(r, "depth"))
            for r in json.loads(z.read("refs.json"))
        ]
        data = json.loads(z.read("eval.json"))
        anchors = {}
        poses = {}
        test = []
        chart = []
        both = 0
        for r in data:
            g = r["group"]
            ref = refs[g]
            j = positions(r["state"])
            b = ref["board"]
            surface = (
                board_surface(decode_depth(raw(r, "depth")), b, b["dims"])
                if "depth" in r["files"]
                else None
            )
            count = 0
            for s in SIDES:
                arm = local_features(raw(r, s), j, s, ref)
                d = arm["fit"]
                check(
                    d["status"] == r["arms"][s]["fit"]["status"],
                    "unexpected wrist result",
                )
                count += int(d["status"] == "image_only")
                key = (g, s)
                try:
                    cam = Pose(arm["eye"], arm["rot"])
                    if key not in anchors:
                        anchors[key] = bind(arm, ref)
                        poses[key] = [cam]
                        continue
                    obs = registered(arm, ref, anchors[key])
                    if surface is None:
                        continue
                    validate_surface(surface)
                except ValueError:
                    continue

                def err(x):
                    return abs((x - surface["center"][:2]) @ normal(surface)) * 1000

                x = obs["raw_xy_m"]
                y = obs["section_xy_m"]
                test.append((err(x), err(y)))
                if all(
                    np.linalg.norm(cam.origin - p.origin) >= 0.004
                    or np.linalg.norm(cam.R - p.R) >= 0.05
                    for p in poses[key]
                ):
                    poses[key].append(cam)
                    chart.append(test[-1])
            both += int(count == 2)
        stats = dict(
            frames=len(data),
            paired_images=both,
            all_rows=len(test),
            different_poses=len(chart),
            raw=summary([r[0] for r in chart]),
            registered=summary([r[1] for r in chart]),
        )
        expected = json.loads(z.read("score.json"))
        check(
            both == expected["image"]["both"]
            and len(chart) == expected["distinct"]["registered_mm"]["n"],
            "coverage changed",
        )
        for k, new in [("original_mm", "raw"), ("registered_mm", "registered")]:
            check(
                abs(stats[new]["median"] - expected["distinct"][k]["median"]) < 0.02,
                "median drift",
            )
        return stats


if __name__ == "__main__":
    print(json.dumps(audit(HERE / "65_定位_复现.zip"), indent=1))
