from datasets import *
import subprocess
from PIL import Image, ImageDraw, ImageFont

cv2.setNumThreads(1)


def banner(text, w, h, font, color="white"):
    im = Image.new("RGB", (w, h), "#102435")
    ImageDraw.Draw(im).text(
        (16, h // 2),
        text,
        fill=color,
        anchor="lm",
        font=ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", font),
    )
    return np.array(im)[:, :, ::-1].copy()


def run():
    src = ROOT / "v016_live.mp4"
    r = load(ROOT / "v016_measured.json")
    cap = cv2.VideoCapture(str(src))
    assert cap.isOpened() and cap.get(5) == 5
    target = ROOT / "v016_compare.mp4"
    with subprocess.Popen(
        [
            "ffmpeg",
            "-loglevel",
            "error",
            "-n",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "bgr24",
            "-s",
            "1280x824",
            "-r",
            "5",
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-threads",
            "3",
            "-pix_fmt",
            "yuv420p",
            "-crf",
            "16",
            "-movflags",
            "+faststart",
            str(target),
        ],
        stdin=subprocess.PIPE,
    ) as pr:
        for pair in r["pairs"]:
            videos = []
            label = (
                ("左臂" if pair["pair"][0] == "L" else "右臂")
                + "  /  "
                + pair["pair"][1]
            )
            for k, col, title in [
                ("base", "#99c7fc", "原始指令"),
                ("changed", "#69f2ce", "v016 跟随补偿"),
            ]:
                v = pair[k]
                left = v["side"] == 0
                frames = []
                top = banner(
                    title + "    高度跟随偏差  %+.2f mm" % v["err"][2], 640, 58, 25, col
                )
                cap.set(cv2.CAP_PROP_POS_FRAMES, round(5 * (v["video_s"] - 1)))
                for j in range(40):
                    ok, a = cap.read()
                    assert ok
                    roi = a[210:516, 0:340] if left else a[210:516, 620:960]
                    frames.append(
                        np.vstack(
                            [
                                top,
                                cv2.resize(a[:540], (640, 360)),
                                cv2.copyMakeBorder(
                                    cv2.resize(roi, (320, 288)),
                                    0,
                                    0,
                                    160,
                                    160,
                                    cv2.BORDER_CONSTANT,
                                    value=(53, 36, 16),
                                ),
                                banner(
                                    "原片 %.1f s    ·    指令后 %+.1f s"
                                    % (v["video_s"] + j / 5 - 1, j / 5 - 1),
                                    640,
                                    39,
                                    16,
                                    col,
                                ),
                            ]
                        )
                    )
                videos.append(frames)
            head = banner(
                "65 号    "
                + label
                + "    |    同目标高位对照     ·     真机 1×    ·    高度由关节回算",
                1280,
                79,
                26,
            )
            for a, b in zip(*videos):
                pr.stdin.write(np.vstack([head, np.hstack([a, b])]).tobytes())
        pr.stdin.close()
        assert pr.wait() == 0
    cap.release()


if __name__ == "__main__":
    run()
