from pathlib import Path
import numpy as np, mujoco as mj, sys, json, subprocess

P = Path(__file__).resolve().parent
D = P.parents[1] / "成果展示/Isaac_EX001搭塔"
sys.path.insert(0, str(P.parents[1] / ".tmp/cap_cv"))
import cv2
from PIL import Image, ImageDraw, ImageFont
from time import perf_counter


def read(p):
    return json.loads(p.read_bytes())


cal = read(D / "calibration.json")
m = mj.MjModel.from_xml_path(str(P / "scene.xml"))
d = mj.MjData(m)
tracks = [(read(P / f"track{i}.json"), np.load(P / f"track{i}.npz")) for i in (1, 2, 3)]


def fisheye(i):
    c = cal["wrist"][i]
    k = np.array(c["K"]).reshape(3, 3)
    f = 180 / np.tan(np.deg2rad(55))
    y, x = np.indices((360, 480), dtype=np.float32)
    p = np.stack([(x + 0.5) / 0.75, (y + 0.5) / 0.75], axis=2)
    q = cv2.fisheye.undistortPoints(p.reshape(-1, 1, 2), k, np.array(c["D"])).reshape(
        p.shape
    )
    return (q * f + [239.5, 179.5]).astype("float32")


maps = [fisheye(i) for i in (0, 1)]


def pose(n, t):
    a = tracks[n - 1][1]
    idx = min(np.searchsorted(a["times"], t), len(a["times"]) - 1)
    d.qpos[:] = a["qpos"][idx]
    mj.mj_forward(m, d)


def draw_scene(n, t):
    pose(n, t)
    head.update_scene(d, camera="head")
    h = head.render()
    results = []
    for j, side in enumerate(("left", "right")):
        wrist.update_scene(d, camera=side)
        frame = cv2.remap(
            wrist.render(), maps[j], None, cv2.INTER_LINEAR, borderValue=(25, 36, 48)
        )
        results.append(frame)
    return np.vstack((h, np.hstack(results)))


def getfont(size, bold=False):
    return ImageFont.truetype(
        "C:/Windows/Fonts/msyh" + ("bd" if bold else "") + ".ttc", size
    )


bold = getfont(27, True)
caption = getfont(19)
tiny = getfont(17)
small = getfont(19, True)


def make_snapshot(ident):
    folder = P.parent / "tower_v2/scene" / ("tempo-" + ident)

    def picture(view, size):
        return np.array(Image.open(folder / (view + ".jpg")).resize(size))

    return np.vstack(
        (
            picture("head", (960, 540)),
            np.hstack([picture(s, (480, 360)) for s in ("left", "right")]),
        )
    )


def tc(s):
    return "%02d:%05.2f" % (int(s // 60), s % 60)


def compose(scene, real, n, t, i, event, group, progress):
    bg = Image.new("RGB", (1536, 896), "#101b2b")
    draw = ImageDraw.Draw(bg)
    draw.text((24, 13), f'{group}   /   {event["label"]}', font=bold, fill="#f1f5fe")
    draw.text(
        (1120, 20),
        f"EX001     65     /     {i+1:02d}    ·    50",
        font=small,
        fill="#9eaec8",
    )
    draw.text(
        (24, 64),
        "真机  ·  头部与双腕" if n < 3 else "真机  ·  动作结束快照（固定画面）",
        font=small,
        fill="#6be5c3",
    )
    draw.text((791, 64), "MuJoCo  ·  端点回读 + 段内插值", font=small, fill="#ffbf72")
    draw.text((1285, 64), "源时间  " + tc(t), font=caption, fill="#c3cfe0")
    for k, im in enumerate((real, scene)):
        bg.paste(
            Image.fromarray(im).resize((752, 705), Image.Resampling.BILINEAR),
            (10 + 764 * k, 103),
        )
        for x, l in [(0, "L"), (376, "R")]:
            xx = 19 + 764 * k + x
            draw.rounded_rectangle((xx, 535, xx + 27, 563), 5, "#13243c")
            draw.text((xx + 7, 536), l, font=small, fill="white")
    draw.rectangle((13, 818, 1523, 822), fill="#374a62")
    draw.rectangle((13, 818, 13 + int(1510 * progress), 822), fill="#60daba")
    draw.text(
        (24, 842),
        f'源段 {n}    |    SDK 执行 {event["t1"]-event["t0"]:.2f} s    |    '
        + ("到位残差超限" if event["result"] == "unsettled" else "已回读"),
        font=caption,
        fill="#e2ebf5",
    )
    draw.text(
        (780, 842),
        (
            "木柱随手轨迹为估算，落点来自撤手后的观测"
            if n == 1 and i < 24
            else "长板留在桌面  ·  未闭爪、未试抬"
        ),
        font=caption,
        fill="#cfdaee",
    )
    return bg


def render_all():
    fps = 15
    frames = 0
    num = 0
    marks = []
    start = perf_counter()
    proc = subprocess.Popen(
        [
            "ffmpeg",
            "-loglevel",
            "error",
            "-y",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            "1536x896",
            "-r",
            str(fps),
            "-i",
            "-",
            "-an",
            "-c:v",
            "libx264",
            "-preset",
            "veryfast",
            "-crf",
            "20",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(D / "65_Real2Sim_对照.mp4"),
        ],
        stdin=subprocess.PIPE,
    )
    for n, (meta, a) in enumerate(tracks, 1):
        cap = cv2.VideoCapture(str(D / meta["video"])) if meta["video"] else None
        for j, event in enumerate(meta["events"]):
            group = (
                ("左底柱" if j < 12 else "右底柱" if j < 24 else "长板初次对中")
                if n == 1
                else ("左右腕分手对中" if n == 2 else "长板差量下探")
            )
            first = max(0, event["t0"] - 0.25)
            last = event["t1"] + 0.5
            if cap:
                rate = cap.get(5)
                cap.set(cv2.CAP_PROP_POS_FRAMES, round(rate * first))
            else:
                real = make_snapshot(event["id"])
            marks.append(
                dict(
                    track=n,
                    group=group,
                    index=num,
                    at=frames / fps,
                    label=event["label"],
                    source_start=first,
                    request=event["t0"],
                    end=event["t1"],
                    clip_end=last,
                    snapshot=event["id"],
                    outcome=event["result"],
                )
            )
            N = int(np.ceil((last - first) * fps))
            cache = None
            previous = -100
            for k in range(N):
                t = first + k / fps
                if cap:
                    goal = round(t * rate)
                    while cap.get(cv2.CAP_PROP_POS_FRAMES) < goal - 0.5:
                        assert cap.grab()
                    ok, frame = cap.read()
                    assert ok
                    real = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                sim_time = min(t, event["t1"])
                if sim_time != previous:
                    cache = draw_scene(n, sim_time)
                    previous = sim_time
                final = compose(cache, real, n, t, num, event, group, k / (N - 1))
                if k == N - 1 and num in (3, 5, 11, 23, 28, 36, 45):
                    final.save(P / f"frame{num:02d}.jpg", quality=93)
                proc.stdin.write(final.tobytes())
                frames += 1
            num += 1
            if num % 5 == 0:
                print(num, frames, round(perf_counter() - start, 1), flush=True)
        if cap:
            cap.release()
    proc.stdin.close()
    assert proc.wait() == 0
    (P / "chapters.json").write_text(
        json.dumps(
            dict(fps=fps, duration=frames / fps, chapters=marks),
            ensure_ascii=False,
            indent=2,
        ),
        encoding="utf8",
    )


if __name__ == "__main__":
    with mj.Renderer(m, 540, 960) as head, mj.Renderer(m, 360, 480) as wrist:
        render_all()
