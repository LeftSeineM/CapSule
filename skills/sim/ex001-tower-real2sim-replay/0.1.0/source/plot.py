from pathlib import Path
import json, numpy as np
from PIL import Image, ImageFont, ImageDraw

D = Path(__file__).resolve().parents[2] / "成果展示/Isaac_EX001搭塔"
raw = json.loads((D / "65_Real2Sim_跨段验证.json").read_bytes())
img = Image.new("RGB", (1580, 1000), "#f3f6f8")
draw = ImageDraw.Draw(img)
navy = "#112940"
text = "#23415b"
gray = "#567184"
green = "#007568"
red = "#c95626"


def label(x, y, s, size=23, fill=text, bold=False, anchor="la"):
    font = ImageFont.truetype(
        "C:/Windows/Fonts/msyh" + ("bd" if bold else "") + ".ttc", size
    )
    draw.text((x, y), s, fill, font=font, anchor=anchor)


label(58, 38, "REAL-TO-SIM    /    65 号双腕投影核验", 21, green, True)
label(58, 90, "同一根长板，左右腕需要不同的投影修正", 40, navy, True)
label(
    58,
    161,
    "用第三段的 4 个姿态拟合每侧图像偏移，另两段各取 6 和 7 个姿态做验证。值为实拍减去模型投影。",
    23,
    gray,
)
for i, side in enumerate(["left", "right"]):
    left = 53 + i * 752
    draw.rounded_rectangle((left, 223, left + 720, 825), 22, fill="white")
    arr = [r for r in raw["rows"] if r["side"] == side and r["track"] < 3]
    assert len(arr) == 13
    before = np.array([r["error_px"] for r in arr])
    after = np.array([r["residual_px"] for r in arr])
    label(left + 30, 245, ["左腕", "右腕"][i], 28, navy, True)
    label(left + 30, 302, "横向平均绝对误差", 19, gray)
    label(
        left + 30,
        341,
        f"{np.mean(abs(before)):.2f} → {np.mean(abs(after)):.2f} px",
        37,
        green,
        True,
    )
    label(left + 667, 367, "13 个验证点", 19, gray, False, "ra")
    xx = np.linspace(left + 102, left + 667, len(arr))

    def yy(v):
        return 718 - v * 5.9

    for tick in [40, 30, 20, 10, 0, -10]:
        y = yy(tick)
        draw.line(
            (left + 79, y, left + 690, y),
            fill="#acbfcd" if tick == 0 else "#e2e9ee",
            width=2,
        )
        label(left + 64, y, str(tick), 18, gray, False, "rm")
    label(left + 80, 420, "中心偏差 / px", 18, gray)
    draw.line(
        ((xx[5] + xx[6]) / 2, 451, (xx[5] + xx[6]) / 2, 781), fill="#b3c0cd", width=2
    )
    for x, a, b in zip(xx, before, after):
        draw.line((x, yy(a), x, yy(b)), fill="#b6c8d7", width=4)
        for value, color in [(a, red), (b, green)]:
            y = yy(value)
            draw.ellipse((x - 7, y - 7, x + 7, y + 7), fill=color)
    label((xx[0] + xx[5]) / 2, 793, "底柱外移录像", 17, gray, False, "mm")
    label((xx[6] + xx[-1]) / 2, 793, "分手对中录像", 17, gray, False, "mm")
for j, (col, word) in enumerate([(red, "原始投影"), (green, "修正后投影")]):
    x = 62 + 230 * j
    draw.ellipse((x, 860, x + 16, 876), fill=col)
    label(x + 26, 851, word, 21, text)
label(
    62,
    906,
    "两段来自同一桌面布局。这里校验图像重合程度，无法直接推断手指到板面的真实间隙或抓取成功率。",
    22,
    gray,
)
label(
    62,
    950,
    "投影修正量 = 该侧拟合系数 × 板宽投影。仅用于离线画面对齐，真机标定保持原值。",
    19,
    gray,
)
img.save(D / "65_Real2Sim_跨段验证.png")
