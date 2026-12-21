"""Read archived evidence only. Run from the project workspace or this directory."""

from pathlib import Path
import sys, os, json

import numpy as np

D = Path(__file__).resolve().parent
W = D.parents[1]
os.chdir(W)
sys.path[:0] = [
    str(D),
    str(W / ".tmp/cap_cv"),
    str(W / ".tmp"),
    str(W / ".tmp/sdk-tower"),
]
from robot import fk


from tower_signals import wood_alignment

import cv2

OUT = D / "65_1219离线_"


def write(suffix, x):
    Path(str(OUT) + suffix).write_text(
        json.dumps(
            x, ensure_ascii=False, indent=2, default=lambda v: np.asarray(v).tolist()
        ),
        encoding="utf8",
    )


def points(q):
    return np.array([fk(i, x[:6])[0] for i, x in enumerate(q)])


from tower_signals import wood_alignment

store = W / ".tmp/tower_v2/scene"


def shot(id):
    return json.loads((store / ("tempo-" + id) / "observe.json").read_bytes())["state"]


def measure(im):
    r = wood_alignment(im)
    return None if not r else [r[k] for k in ["center_px", "gap_px", "angle"]]


table = []
for title in ["外移", "分手对中"]:
    name = "65_1219" + title
    a = json.loads((D / (name + "_回执.json")).read_bytes())
    rows = a[-1]["records"] if isinstance(a, list) else a["commands"]
    video = cv2.VideoCapture(str(D / (name + "_全程.mp4")))
    assert video.isOpened() and int(video.get(3)) == 960 and int(video.get(4)) == 900
    for row in rows:
        ident = row.get("id", row.get("snapshot"))
        command = row.get("command", row.get("request"))
        target = points(np.array(command["path"][-1]))
        actual = points(np.array(shot(ident)["q"]).reshape(2, 6))
        sec = row["video_s"] + row["reply"]["elapsed_s"] + 0.6
        video.set(cv2.CAP_PROP_POS_FRAMES, round(sec * video.get(5)))
        ok, frame = video.read()
        assert ok
        for i, side in enumerate(["left", "right"]):
            raw = cv2.imdecode(
                np.frombuffer(
                    (store / ("tempo-" + ident) / (side + ".jpg")).read_bytes(),
                    np.uint8,
                ),
                1,
            )
            obs = cv2.resize(frame[540:, i * 480 : i * 480 + 480], (640, 480))
            table.append(
                dict(
                    source=name,
                    id=ident,
                    side=side,
                    t=sec,
                    raw=measure(raw),
                    video=measure(obs),
                    error_mm=float(np.linalg.norm(actual[i] - target[i]) * 1000),
                    joint_residual=row["reply"]["residual_rad"],
                )
            )
    video.release()
valid = [r for r in table if r["raw"] and r["video"]]
print(
    "frames",
    len(table),
    "matches",
    len(valid),
    "offset diff median/max",
    np.percentile([abs(r["raw"][0] - r["video"][0]) for r in valid], [50, 100]),
)
print("tcp err", np.percentile([r["error_mm"] for r in table], [50, 100]))
last = []
for id in [
    "e730bc05",
    "915da21e",
    "24a2935b",
    "eaba0606",
    "711c89cb",
    "e88798bb",
    "da084622",
    "420b5939",
    "60026856",
    "03a91171",
    "23d20ce3",
]:
    lines = (store / ("tempo-" + id) / "log.txt").read_text().splitlines()
    rep = json.loads(next(x[6:] for x in lines if x.startswith("REPLY ")))
    a = json.loads(lines[0])
    row = dict(
        id=id,
        kind=a["kind"],
        sdk_s=rep["elapsed_s"],
        outcome=rep["outcome"],
        grip=shot(id)["grips"],
    )
    if a["kind"] == "segment":
        start, end = [points(np.array(x)) for x in [a["path"][0], a["path"][-1]]]
        actual = points(np.array(shot(id)["q"]).reshape(2, 6))
        row.update(
            request_mm=1000 * (end - start),
            actual_mm=1000 * (actual - start),
            error_mm=np.linalg.norm(actual - end, axis=1) * 1000,
        )
    last.append(row)
print("latest", sum(x["sdk_s"] for x in last), last[6])
write("真机跟随.json", dict(movie_check=table, latest=last))
