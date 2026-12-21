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

from tower_clearance import mesh, arm_models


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
from tower_perception import Wrist
from align_vision import edges

from PIL import Image, ImageDraw, ImageFont
import subprocess

arms = arm_models()
archive = W / ".tmp/sdk-tower/legacy-restart-live"
rows = {}
for l in (archive / "board3_stages.jsonl").read_bytes().splitlines():
    r = json.loads(l)
    if r["event"] != "capture":
        continue
    k = r["name"]
    row = dict(
        grip=r["g"],
        wall=r["wall"],
        xyz=points(r["q"]),
        tip_above_assumed_top_mm=[],
        wrist={},
    )
    for i, side in enumerate(["left", "right"]):
        q = r["q"][i]
        tip = mesh(arms[i], np.array(q), r["g"][i])[:, 2].min()
        row["tip_above_assumed_top_mm"].append((tip - 0.773) * 1000)
        path = archive / f"board3_{k}_{side}.jpg"
        if path.exists():
            im = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), 1)
            c = wood_alignment(im)
            if c:
                row["wrist"][side] = {v: c[v] for v in ("center_px", "gap_px", "angle")}
            if k in ["cclear", "frightseat", "bcontact"]:
                cam = Wrist((im, r["joints"]), side)
                widths = []
                for dz in [-0.01, 0, 0.01, 0.02, 0.03]:
                    m = edges(cam.view(tip - dz), 66, False)
                    widths.append(m[2] if m else None)
                row["wrist"][side + "width"] = widths
    rows[k] = row
    if k == "mwithdraw":
        break
for k in ["cclear", "dclose", "frightseat", "gcloseright", "hlift"]:
    print(k, rows[k]["wrist"], rows[k]["tip_above_assumed_top_mm"])
print((rows["frightseat"]["xyz"] - rows["eopenright"]["xyz"]) * 1000)
print((rows["hlift"]["xyz"] - rows["gcloseright"]["xyz"]) * 1000)
write("旧真机复盘.json", rows)


def font(sz, b=False):
    return ImageFont.truetype(
        "C:/Windows/Fonts/msyh" + ("bd" if b else "") + ".ttc", sz
    )


canvas = Image.new("RGB", (1450, 600), "#101e2e")
draw = ImageDraw.Draw(canvas)
draw.text(
    (32, 20), "同一次真机抓板   /   右手重抓前后", font=font(36, True), fill="white"
)
for i, (name, title) in enumerate(
    [
        ("dclose", "首次闭爪 · 右侧夹空"),
        ("gcloseright", "右手重新定位并闭爪"),
        ("hlift", "双手试抬 · 两端保持"),
    ]
):
    x = 26 + i * 474
    im = Image.open(archive / ("board3_" + name + "_head.jpg"))
    im = im.crop((180, 220, 1100, 720)).resize((450, 245))
    canvas.paste(im, (x, 119))
    draw.text((x, 382), title, font=font(23, True), fill="#9eebd7")
    draw.text(
        (x, 433),
        "左 %.3f / 右 %.3f rad" % tuple(rows[name]["grip"]),
        font=font(22),
        fill="white",
    )
draw.text(
    (32, 520),
    "右手重定位时，末端前移约 9.4 mm、下降约 9.4 mm。两项同时变化，无法单独归因。",
    font=font(22),
    fill="#c2d6ed",
)
canvas.save(str(OUT) + "重抓对照.jpg", quality=94)
subprocess.run(
    [
        "ffmpeg",
        "-v",
        "error",
        "-y",
        "-ss",
        str(3475 / 15),
        "-i",
        str(D / "65号真机搭塔_整塔三视角展示.mp4"),
        "-frames:v",
        "799",
        "-an",
        "-c:v",
        "libx264",
        "-preset",
        "veryfast",
        "-crf",
        "18",
        str(OUT) + "旧真机长板.mp4",
    ],
    check=True,
)
