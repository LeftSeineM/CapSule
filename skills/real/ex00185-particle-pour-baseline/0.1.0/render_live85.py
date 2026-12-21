"""Time-synchronized real-camera replay, with measured motion kept at 1×."""
import bisect
import io
import json
import subprocess
import sys
from datetime import datetime
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


ROOT = Path("成果展示/85号瓶中流体倒入黑碗")
FPS = 15
FONT = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 19)
SMALL = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 15)


def timeline(run):
    indexes = {}
    for view in ("head", "left", "right"):
        rows = [json.loads(line) for line in (ROOT / f"{run}-{view}.jsonl").read_text().splitlines()]
        indexes[view] = rows
    start = max(rows[0][0] for rows in indexes.values())
    end = min(rows[-1][0] for rows in indexes.values())
    events = [json.loads(line) for line in (ROOT / f"{run}-events.jsonl").read_text().splitlines()]
    moves = []
    active = None
    for row in events:
        if row["event"] == "begin":
            if active:
                moves.append((*active, row["wall"]))
            active = (row["wall"], row.get("stage", "操作"))
        elif row["event"] in ("endpoint", "open_observed", "open_accepted", "close_observed", "close_readback", "sealed", "error") and active:
            moves.append((*active, row["wall"] + .5))
            active = None
    boundaries = sorted({start, end, *(min(end, max(start, t)) for lo, _, hi in moves for t in (lo, hi))})
    segments = []
    for lo, hi in zip(boundaries, boundaries[1:]):
        if hi - lo <= .001:
            continue
        mid = (lo + hi) / 2
        stage = next((label for a, label, b in moves if a <= mid <= b), None)
        segments.append({"run": run, "device_start": lo, "device_end": hi,
                         "stage": stage or "等待／观测复核", "speed": 1 if stage else 10})
    return indexes, segments


def render(runs, name):
    index_cache = {}
    segments = []
    for run in runs:
        index_cache[run], group = timeline(run)
        segments.extend(group)
    cursor = 0
    for seg in segments:
        seg["frames"] = max(1, round((seg["device_end"] - seg["device_start"]) * FPS / seg["speed"]))
        seg["play_start"] = cursor / FPS
        cursor += seg["frames"]
        seg["play_end"] = cursor / FPS
    duration = cursor / FPS
    output = ROOT / f"{name}.mp4"
    command = ["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
               "-s", "1280x610", "-r", str(FPS), "-i", "-", "-an", "-c:v", "libx264",
               "-preset", "fast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(output)]
    proc = subprocess.Popen(command, stdin=subprocess.PIPE)
    files = {}
    stamps = {}
    prev = None
    try:
        for seg in segments:
            run = seg["run"]
            if run != prev:
                for f in files.values():
                    f.close()
                files = {n: (ROOT / f"{run}-{n}.mjpg").open("rb") for n in ("head", "left", "right")}
                stamps = {n: [row[0] for row in rows] for n, rows in index_cache[run].items()}
                prev = run
            for i in range(seg["frames"]):
                t = seg["device_start"] + (seg["device_end"] - seg["device_start"]) * i / seg["frames"]
                canvas = Image.new("RGB", (1280, 610), "#141d28")
                for view, size, location in [("head", (896, 504), (0, 42)),
                                             ("left", (384, 252), (896, 42)),
                                             ("right", (384, 252), (896, 294))]:
                    rows = index_cache[run][view]
                    index = min(len(rows) - 1, bisect.bisect_left(stamps[view], t))
                    if index and abs(rows[index-1][0]-t)<abs(rows[index][0]-t):
                        index -= 1
                    timestamp, offset, length = rows[index]
                    if abs(timestamp-t)>.15:
                        raise ValueError(f"Missing synchronized {view} frame at {t}")
                    files[view].seek(offset)
                    frame = Image.open(io.BytesIO(files[view].read(length))).convert("RGB")
                    canvas.paste(frame.resize(size), location)
                draw = ImageDraw.Draw(canvas)
                played = seg["play_start"] + i / FPS
                draw.text((14, 9), f"EX001-85  {seg['stage']}  ·  {seg['speed']}×", font=FONT, fill="white")
                draw.text((975, 9), f"{played:05.1f} / {duration:05.1f} s", font=FONT, fill="white")
                for n, y in [("头部", 49), ("左腕", 49), ("右腕", 301)]:
                    draw.text((8 if n == "头部" else 904, y), n, font=SMALL, fill="#ffffff", stroke_width=1, stroke_fill="#17212b")
                draw.text((15, 552), f"设备时间 {datetime.fromtimestamp(t).strftime('%H:%M:%S')} · {run[-6:]} · 会话间隔跳切", font=SMALL, fill="#d4e2f7")
                for part in segments:
                    x0 = 15 + int(1250 * part["play_start"] / duration)
                    x1 = 15 + int(1250 * part["play_end"] / duration)
                    draw.rectangle((x0, 583, max(x0, x1-1), 598), fill="#3caa7c" if part["speed"] == 1 else "#428ad2")
                pointer = 15 + int(1250 * played / duration)
                draw.rectangle((pointer-1, 578, pointer+1, 603), fill="white")
                proc.stdin.write(canvas.tobytes())
    finally:
        for f in files.values():
            f.close()
        proc.stdin.close()
    if proc.wait():
        raise RuntimeError("ffmpeg failed")
    (ROOT / f"{name}-时间映射.json").write_text(json.dumps({"fps": FPS, "duration": duration, "segments": segments}, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    render(sys.argv[2:], sys.argv[1])
