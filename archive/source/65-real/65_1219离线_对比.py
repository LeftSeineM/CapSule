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

from tower_clearance import mesh, arm_models, screen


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


from PIL import Image, ImageDraw, ImageFont

arms = arm_models()

A = W / ".tmp/tower_v2"
inputs = [
    (A / "runs/1217-114831_board_long/shots", "01_approach_ok"),
    (A / "runs/1217-114831_board_long/shots", "02_close_ok"),
    (A / "runs/1217-114900_board_long/shots", "01_lift_ok"),
    (A / "scene/tempo-93851600", "observe"),
]


def font(sz, b=False):
    return ImageFont.truetype(
        "C:/Windows/Fonts/msyh" + ("bd" if b else "") + ".ttc", sz
    )


canvas = Image.new("RGB", (1352, 1160), "#101e2e")
draw = ImageDraw.Draw(canvas)
draw.text(
    (35, 19), "长板抓取   /   左右腕同尺度回放", fill="white", font=font(34, True)
)
draw.text(
    (35, 78), "12 月 17 日  ·  试抬前的开爪画面", fill="#a3edd7", font=font(25, True)
)
draw.text(
    (35, 609),
    "12 月 19 日  ·  下探停止时的开爪画面",
    fill="#a3edd7",
    font=font(25, True),
)
records = []
for directory, tag in inputs:
    state = json.loads((directory / (tag + ".json")).read_bytes())["state"]
    for i, name in enumerate(["left", "right"]):
        file = directory / (("" if tag == "observe" else tag + "_") + name + ".jpg")
        im = cv2.imdecode(np.frombuffer(file.read_bytes(), np.uint8), 1)
        q = state["q"][6 * i : 6 * i + 6]
        g = state["grips"][i]
        tip = mesh(arms[i], np.array(q), g)[:, 2].min()
        cue = wood_alignment(im)
        xyz = fk(i, q)[0]
        row = dict(tag=tag, side=name, grip=g, tcp=xyz, low_tip=tip)
        if cue and tag in ["01_approach_ok", "observe"]:
            l, r, y = cue["jaws"]
            board_width = round(r - l - 2 * cue["half_clearance"], 1)
            row.update(
                off=cue["center_px"],
                gap=cue["gap_px"],
                projected_width=board_width,
                ratio=board_width / (r - l),
            )
            x = 24 + 656 * i
            top = 126 if tag != "observe" else 657
            img = Image.fromarray(im[:, :, ::-1]).resize((624, 468))
            canvas.paste(img, (x, top))
            screen = lambda u, v: (int(x + u * 0.975), int(top + v * 0.975))
            draw.line([screen(l, y), screen(r, y)], fill="#05e9ce", width=3)
            for a, b in [cue["polygon"][2], cue["polygon"][3]]:
                draw.ellipse(
                    [screen(a - 5, b - 5), screen(a + 5, b + 5)], fill="#ffbd45"
                )
            draw.rectangle([x, top, x + 624, top + 43], fill="#20374d")
            draw.text(
                (x + 10, top + 6),
                ("左腕" if i == 0 else "右腕")
                + f"   板宽投影 {board_width:.0f} px    中心偏差 {row['off']:+.1f} px",
                font=font(20),
                fill="white",
            )
        records.append(row)
        print(row)
write("腕图对比.json", records)
canvas.save(str(OUT) + "腕图对比.jpg", quality=94)
