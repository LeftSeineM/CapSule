from pathlib import Path
import sys, base64, json

P = Path(__file__).resolve().parent
D = P.parents[1] / "成果展示/Isaac_EX001搭塔"
template = (P / "viewer.template.html").read_text(encoding="utf8")
data = (P / "web.json").read_text(encoding="utf8")
if "--test" in sys.argv:
    video = D / "65_1219离线_试抬对照.mp4"
    page = P / "test.html"
else:
    video = D / "65_Real2Sim_对照.mp4"
    page = D / "65_Real2Sim_交互回放.html"
    record = json.loads(data)
    assert (
        record["chapters"] == json.loads((P / "chapters.json").read_bytes())["chapters"]
    )
import numpy as np


def datauri(name, typ):
    return (
        "data:" + typ + ";base64," + base64.b64encode((D / name).read_bytes()).decode()
    )


counts = np.load(P / "isaac/input.npz")["counts"]
events = json.loads((P / "track3.json").read_bytes())["events"]
entries = [
    dict(label=e["label"], start=round(t * 0.004, 4))
    for e, t in zip(events, np.r_[0, counts.cumsum()[:-1]])
]
template = (
    template.replace("@AB@", datauri("65_Real2Sim_试抬对照.mp4", "video/mp4"))
    .replace("@TIMES@", json.dumps(entries, ensure_ascii=False))
    .replace("@GPU@", datauri("65_Real2Sim_Isaac.mp4", "video/mp4"))
    .replace("@PLOT@", datauri("65_Real2Sim_跨段验证.png", "image/png"))
    .replace("@STILL@", datauri("65_Real2Sim_三视角.jpg", "image/jpeg"))
)
src = "data:video/mp4;base64," + base64.b64encode(video.read_bytes()).decode()
page.write_text(
    template.replace("@DATA@", data).replace("@FILM@", src), encoding="utf8"
)
print(page, page.stat().st_size)
