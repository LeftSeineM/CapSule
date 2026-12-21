"""Post-hoc check of publicly observable camera and encoder outputs only."""

from build import *
from vision import cloud
from PIL import Image, ImageDraw, ImageFont
import cv2, subprocess

scene = read(D / "65_1219离线_新布局.json")["scene"]
b = scene["long"]
a = np.array(b["axis"])
c = np.array(b["center"])
n = np.array([a[1], -a[0]])
reports = {}


def height(x):
    xyz = cloud(x["depth"])
    rel = xyz[:, :, :2] - c
    mask = (abs(rel @ a) < 0.042) & (abs(rel @ n) < 0.019) & (x["depth"] > 0)
    z = xyz[:, :, 2][mask]
    return [float(v * 1000) for v in np.percentile(z, [10, 50, 90])], int(len(z))


for h in [21, 15]:
    folder = P / "ab" / f"output{h}"
    if not folder.exists():
        continue
    obs = {}
    for k in [100, 850, 1200, 1700, 1850]:
        frame = dict(np.load(folder / f"obs{k}.npz"))
        z, npt = height(frame)
        obs[k] = dict(
            t=k * 0.004,
            board_z_mm=z,
            n=npt,
            grips=frame["grip"].tolist(),
            tips=np.stack([fk(i, q)[0] for i, q in enumerate(frame["q"])]).tolist(),
        )
        print(h, k, z, npt, obs[k]["grips"])
    fb = np.load(folder / "feedback.npz")["readings"].reshape(-1, 2, 8)
    gaps = fb[:, :, 6] - fb[:, :, 7] + 0.13
    held = gaps[1550:1925]
    reports[h] = dict(
        observations=obs,
        min_grip=held.min(0).tolist(),
        max_grip=held.max(0).tolist(),
        dz_mm=[
            obs[k]["board_z_mm"][1] - obs[100]["board_z_mm"][1] for k in (1700, 1850)
        ],
        runtime=read(folder / "summary.json"),
    )
    print(reports[h]["dz_mm"], reports[h]["min_grip"], reports[h]["max_grip"])
if len(reports) < 2:
    sys.exit()
(D / "65_Real2Sim_试抬核验.json").write_text(json.dumps(reports, indent=2))


def font(n, b=False):
    return ImageFont.truetype("C:/Windows/Fonts/msyh" + ("bd" if b else "") + ".ttc", n)


head = font(25, True)
regular = font(21)
small = font(17)
vid = [cv2.VideoCapture(str(P / "ab" / f"output{h}" / "replay.mp4")) for h in [21, 15]]
proc = subprocess.Popen(
    [
        "ffmpeg",
        "-v",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        "1600x984",
        "-r",
        "10",
        "-i",
        "-",
        "-c:v",
        "libx264",
        "-crf",
        "18",
        "-pix_fmt",
        "yuv420p",
        str(D / "65_Real2Sim_试抬对照.mp4"),
    ],
    stdin=subprocess.PIPE,
)
for k in range(120):
    canvas = Image.new("RGB", (1600, 984), "#111e2c")
    draw = ImageDraw.Draw(canvas)
    label = next(
        txt
        for until, txt in [
            (19, "接近"),
            (36, "下探"),
            (50, "闭爪"),
            (62, "试抬"),
            (77, "保持"),
            (89, "下降"),
            (97, "松爪"),
            (120, "撤手"),
        ]
        if k < until
    )
    draw.text(
        (20, 12),
        f"Isaac Sim　 /　 同一布局的抓取高度对照　 ·　 {label}",
        font=head,
        fill="white",
    )
    draw.text((1320, 15), f"仿真时间    {k/10:.1f} s", font=regular, fill="#d0dcea")
    for i, h in enumerate([21, 15]):
        ok, im = vid[i].read()
        assert ok
        y = 60 + i * 430
        draw.text(
            (20, y + 8),
            f"末端参考点离桌   {h} mm",
            font=head,
            fill=["#ffc088", "#7be1c7"][i],
        )
        draw.text((670, y + 12), "左腕", font=regular, fill="white")
        draw.text((1140, y + 12), "右腕", font=regular, fill="white")
        canvas.paste(Image.fromarray(cv2.cvtColor(im, cv2.COLOR_BGR2RGB)), (0, y + 51))
    draw.text(
        (20, 934),
        "独立仿真　·　27°  接近角　·　192 mm  抓点间距　·　46 mm  试抬　·　每档一次，未向真机发送指令",
        font=regular,
        fill="#ccdae7",
    )
    if k == 74:
        canvas.save(D / "65_Real2Sim_试抬末帧.jpg", quality=94)
    proc.stdin.write(canvas.tobytes())
proc.stdin.close()
assert proc.wait() == 0
for cap in vid:
    cap.release()
