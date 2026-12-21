from build import *
import cv2
from PIL import Image, ImageDraw, ImageFont
import shutil, csv


def font(n, b=False):
    return ImageFont.truetype("C:/Windows/Fonts/msyh" + ("bd" if b else "") + ".ttc", n)


def show(row, imgs):
    for j, im in enumerate(imgs):
        if j:
            canvas.paste(Image.fromarray(im), (680 + 490 * (j - 1), row))
        else:
            canvas.paste(Image.fromarray(im), (30, row))


def shot(i):
    return np.asarray(
        Image.open(snap("da084622") / (i + ".jpg")).resize(
            (640, 360) if i == "head" else (480, 360)
        )
    )


def remap(raw, i):
    c = CAL["wrist"][i]
    K = np.array(c["K"]).reshape(3, 3)
    K[:2] *= 0.75
    target = K.copy()
    target[0, 0] = target[1, 1] = (target[0, 0] + target[1, 1]) / 2
    target[:2, 2] = [240, 180]
    a, b = cv2.fisheye.initUndistortRectifyMap(
        K, np.array(c["D"]), np.eye(3), target, (480, 360), cv2.CV_32FC1
    )
    return cv2.remap(raw, a, b, cv2.INTER_LINEAR)


def loadshot(file, sec):
    v = cv2.VideoCapture(str(file))
    v.set(1, round(sec * v.get(5)))
    ok, im = v.read()
    v.release()
    assert ok
    im = cv2.cvtColor(im, cv2.COLOR_BGR2RGB)
    return [im[:, :640], im[:, 640:1120], im[:, 1120:]]


canvas = Image.new("RGB", (1680, 1020), "#101b2b")
pen = ImageDraw.Draw(canvas)
pen.text(
    (30, 19),
    "差量下探结束   /   EX001   ·   65 号归档与 Isaac Sim",
    font=font(33, True),
    fill="white",
)
pen.text((30, 84), "实拍   /   头部", font=font(21, True), fill="#71e3c8")
pen.text((680, 84), "左腕   /   鱼眼转针孔", font=font(21, True), fill="#71e3c8")
pen.text((1170, 84), "右腕   /   鱼眼转针孔", font=font(21, True), fill="#71e3c8")
show(125, [shot("head"), remap(shot("left"), 0), remap(shot("right"), 1)])
pen.text((30, 515), "仿真   /   第 7 段末，25.2 s", font=font(21, True), fill="#ffbd7a")
pen.text((680, 515), "左腕   /   针孔", font=font(21, True), fill="#ffbd7a")
pen.text((1170, 515), "右腕   /   针孔", font=font(21, True), fill="#ffbd7a")
show(555, loadshot(P / "isaac/output/replay.mp4", 25.2))
pen.text(
    (30, 943),
    "同一组关节端点附近的画面。相机畸变、安装外参、指腹形状和材质均会影响投影。",
    font=font(22),
    fill="#c8d4e2",
)
canvas.save(D / "65_Real2Sim_三视角.jpg", quality=94)
inp = np.load(P / "isaac/input.npz")
fb = np.load(P / "isaac/output/feedback.npz")
timeline = read(P / "track3.json")["events"]
rows = []
for j, tick in enumerate(inp["counts"].cumsum() - 1):
    x = timeline[j]
    ref, xsim = inp["q"][tick], fb["readings"][tick]
    assert np.max(abs(ref.reshape(2, 8)[:, :6].ravel() - x["measure"]["q"])) < 1e-6
    for i, side in enumerate(["left", "right"]):
        goals = ref.reshape(2, 8)[i]
        value = xsim.reshape(2, 8)[i]
        delta = 1000 * (fk(i, value[:6])[0] - fk(i, goals[:6])[0])
        rows.append(
            [
                j + 1,
                x["label"],
                x["id"],
                side,
                (tick + 1) * 0.004,
                max(abs(value[:6] - goals[:6])),
                *delta,
                np.linalg.norm(delta),
                goals[6] - goals[7] + 0.13,
                value[6] - value[7] + 0.13,
            ]
        )
with (D / "65_Real2Sim_端点.csv").open("w", encoding="utf-8-sig", newline="") as stream:
    writer = csv.writer(stream)
    writer.writerow(
        [
            "序号",
            "动作",
            "本地快照",
            "侧别",
            "仿真秒",
            "最大关节差rad",
            "Δx_mm",
            "Δy_mm",
            "Δz_mm",
            "末端差mm",
            "归档开度rad",
            "仿真开度rad",
        ]
    )
    writer.writerows(rows)
print("endpoints p50/max", np.percentile([r[-3] for r in rows], [50, 100]), rows[12:14])
shutil.copy2(P / "isaac/output/replay.mp4", D / "65_Real2Sim_Isaac.mp4")
