"""Render the measured table and wrist checks from the archived stationary captures."""

from v018_checked import *
import matplotlib as mpl

mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
from datetime import datetime, timezone, timedelta

mpl.rcParams.update(
    {
        "font.family": "Microsoft YaHei",
        "axes.unicode_minus": False,
        "font.size": 11,
        "axes.edgecolor": "#c1cbd2",
        "text.color": "#113049",
        "xtick.color": "#436076",
        "ytick.color": "#436076",
    }
)


def get(k):
    return json.loads(out("check_" + k + ".json").read_bytes())


a = get("D")
b = get("C")
with zipfile.ZipFile(out("frames.zip")) as z, tempfile.TemporaryDirectory() as tmp:
    n = json.loads(z.read("names.json"))[-1]
    for k in z.namelist():
        if k.startswith(n + "/"):
            z.extract(k, tmp)
    m = read(Path(tmp) / n / "map.npz")
    rows, _ = raw_burst(Path(tmp) / n)
    t, d, j, f = rows[-1]
    assert t == a["samples"][-1]["stamp"]
    out("head.jpg").write_bytes(f["head"])
fig = plt.figure(figsize=(13, 8), dpi=116, facecolor="#f8fafc")


def title(x, y, text, size=13, bold=False):
    fig.text(
        x, y, text, va="center", fontsize=size, weight="bold" if bold else "normal"
    )


title(0.038, 0.951, "65 号    /    长板定位复测", 22, True)
title(
    0.62,
    0.95,
    datetime.fromtimestamp(t, timezone(timedelta(hours=8))).strftime(
        "%Y-%m-%d  %H:%M:%S"
    )
    + "   北京时间    ·    双臂静止",
    11,
)
title(0.038, 0.876, "头部实拍    /    虚线为长板顶面轮廓", 13, True)
title(0.536, 0.876, "俯视网格    /    灰色无可靠高度", 13, True)
ax = fig.add_axes([0.038, 0.452, 0.456, 0.393])
ax.imshow(rgb(f["head"])[:, :, ::-1])
ax.axis("off")
s = a["samples"][-1]
q = np.array(s["corners"])
xy = pix(np.c_[q, design(q) @ m["plane"] + s["height"]], j)
ax.add_patch(Polygon(xy, closed=True, lw=1.7, ls="--", fill=False, edgecolor="#008986"))
ax = fig.add_axes([0.538, 0.477, 0.424, 0.365])
cm = mpl.colormaps["viridis"].copy()
cm.set_bad("#d4dce2")
im = ax.imshow(
    np.ma.masked_where(~np.isin(m["status"], [1, 2]), m["delta"])[:, ::-1],
    extent=[600, -600, 350, 950],
    origin="lower",
    interpolation="nearest",
    cmap=cm,
    vmin=-4,
    vmax=30,
)
ax.set_xlim(340, -340)
ax.set_ylim(350, 710)
ax.set_xticks([300, 150, 0, -150, -300])
ax.set_yticks([400, 500, 600, 700])
ax.tick_params(labelsize=9)
ax.add_patch(
    Polygon(q[:, ::-1], closed=True, lw=1.5, ls="--", fill=False, edgecolor="white")
)
for y, label in zip([161, -151], ["左端", "右端"]):
    ax.text(y, 614, label, ha="center", color="white", fontsize=10, weight="bold")
cb = fig.colorbar(
    im,
    cax=fig.add_axes([0.58, 0.435, 0.313, 0.012]),
    orientation="horizontal",
    ticks=[0, 10, 20, 30],
)
cb.ax.tick_params(labelsize=9, length=2)
title(0.906, 0.439, "mm", 10)
title(0.038, 0.373, "左腕    /    对侧板端紧贴图像边界", 12, True)
title(0.365, 0.373, "右腕    /    对侧板端局部放大", 12, True)
for k, side in enumerate(SIDES):
    ax = fig.add_axes([0.038 + 0.327 * k, 0.087, 0.295, 0.251])
    im = rgb(f[side])[:, :, ::-1]
    ax.imshow(im)
    ax.set_xlim((435, 639) if k == 0 else (0, 204))
    ax.set_ylim(479, 351)
    ax.axis("off")
    if k == 1:
        v = s["views"][side]
        for key, col, sym in [
            ("nominal", "#ea394c", "x"),
            ("adjusted", "#0064ff", "+"),
            ("uv", "#f4a300", "o"),
        ]:
            ax.scatter(
                *v[key],
                s=135,
                marker=sym,
                linewidths=2,
                **(
                    {"color": col}
                    if sym != "o"
                    else {"edgecolors": col, "facecolors": "none"}
                ),
            )
title(0.038, 0.054, "轮廓不完整，未用于三维反投影。", 10)
title(0.365, 0.054, "红叉为原始投影，蓝加号为候选，黄圈为轮廓。", 9)
title(0.69, 0.368, "同一摆位的两次测量", 13, True)
for i, (name, val) in enumerate(
    [
        ("长板中心变化", f"{np.linalg.norm(np.subtract(a['xy'],b['xy'])):.2f} mm"),
        ("板面相对高度", f"{b['height_mm']:.1f}  /  {a['height_mm']:.1f} mm"),
        (
            "左端高度",
            f"{b['end_heights_mm'][0]:.1f}  /  {a['end_heights_mm'][0]:.1f} mm",
        ),
        (
            "右端高度",
            f"{b['end_heights_mm'][1]:.1f}  /  {a['end_heights_mm'][1]:.1f} mm",
        ),
        ("右腕候选残差", "3.45  /  5.08 px"),
    ]
):
    title(0.69, 0.309 - 0.047 * i, name, 11)
    title(0.83, 0.309 - 0.047 * i, val, 11, True)
title(0.69, 0.051, "重复性只描述当前布局，抓取精度待验证。", 10)
fig.savefig(out("overview.png"))
plt.close(fig)
