from datasets import *
import io

P = ROOT
z = zipfile.ZipFile(ROOT / "v002_originals.zip")
obs = zipfile.ZipFile(ROOT / "v002_samples.zip")


def read(path):
    return json.loads(obs.read(path.relative_to(P).as_posix()))


import pickle, subprocess, math, bisect
from PIL import Image, ImageDraw, ImageFont


class FrameReader(pickle.Unpickler):
    def find_class(self, *args):
        raise ValueError("no global objects in JPEG series")


def raw(side, start):
    if start:
        p = P / "v002_fixed65"
        with z.open("v002_fixed65/" + side + ".mjpg") as f:
            for x in z.read("v002_fixed65/" + side + ".jsonl").splitlines():
                _, t, _, off, n = json.loads(x)
                f.seek(off)
                yield t, f.read(n)
    else:
        p = P / "originals/sdk_camera_originals"
        name = side + ("_arm" if side != "head" else "") + "_rgb_stream"
        with z.open("cal2_live/originals/sdk_camera_originals/" + name + ".pkl") as f:
            for x in z.read(
                "cal2_live/originals/sdk_camera_originals/" + name + "_timestamps.jsonl"
            ).splitlines():
                ts, frame = FrameReader(f).load()
                assert abs(ts - json.loads(x)["wall"]) < 0.001
                yield ts, frame


def frames(s, start):
    it = raw(s, start)
    a = next(it)
    b = next(it, None)

    def get(t):
        nonlocal a, b
        while b and t > (a[0] + b[0]) / 2:
            a = b
            b = next(it, None)
        img = cv2.imdecode(np.frombuffer(a[1], np.uint8), 1)
        if img is None:
            raise ValueError("bad image")
        return cv2.resize(
            img, (960, 540) if s == "head" else (480, 360), interpolation=cv2.INTER_AREA
        )

    return a[0], get


tags = {"right_view": "01  右腕主动观察", "home": "02  原生复位"}
spans = [(v, read(P / k / "report.json")) for k, v in tags.items()]


def export(start=False):
    readers = [frames(k, start) for k in ["head", "left", "right"]]
    t0 = max(a for a, b in readers)
    if start:
        tn = min(read(P / "precheck/records.json")["records"][-1]["last"].values())
    else:
        tn = min(
            c["last_wall_s"]
            for c in read(P / "sealed/report.json")["sealed"]["recording"][
                "cameras"
            ].values()
        )
    out = P / ("v002_precheck.mp4" if start else "v002_live.mp4")
    font = ImageFont.truetype("C:/Windows/Fonts/msyhbd.ttc", 23)
    banner = Image.new("RGB", (960, 54), (13, 27, 42))
    d = ImageDraw.Draw(banner)
    with subprocess.Popen(
        [
            "ffmpeg",
            "-loglevel",
            "error",
            "-y",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "bgr24",
            "-s",
            "960x954",
            "-r",
            "15",
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-crf",
            "20",
            "-preset",
            "veryfast",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(out),
        ],
        stdin=subprocess.PIPE,
    ) as proc:
        for n in range(int((tn - t0) * 15)):
            t = t0 + n / 15
            phase = "只读初检" if start else "起点复核"
            for tag, r in spans:
                if t >= r["request_time"]:
                    phase = tag + ("  ·  回读" if t >= r["reply_time"] else "  ·  执行")
            d.rectangle((0, 0, 959, 53), fill=(13, 27, 42))
            d.text(
                (14, 9),
                "65 号   /   白桌定位验证     " + phase,
                font=font,
                fill=(239, 246, 249),
            )
            d.text(
                (940, 25),
                f"1×     +{t-t0:06.2f} s",
                font=font,
                fill=(81, 223, 210),
                anchor="rm",
            )
            head, left, right = [f(t) for _, f in readers]
            proc.stdin.write(
                np.vstack(
                    (np.array(banner)[:, :, ::-1], head, np.hstack((left, right)))
                ).tobytes()
            )
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError("encode")
    print(out.name, t0, tn, flush=True)


if __name__ == "__main__":
    export(True)
    export()
