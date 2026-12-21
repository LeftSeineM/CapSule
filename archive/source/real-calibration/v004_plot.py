from datasets import *
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams.update(
    {"font.family": "Microsoft YaHei", "font.size": 10, "axes.unicode_minus": False}
)
f, ax = plt.subplots(1, 2, figsize=(11.8, 4.6), dpi=139, facecolor="#F5F8FA")
f.subplots_adjust(left=0.075, right=0.97, bottom=0.24, top=0.72, wspace=0.22)
f.text(
    0.055,
    0.887,
    "65 号白桌   /   高度模型的适用范围",
    weight="bold",
    size=17,
    color="#183449",
)
f.text(
    0.056,
    0.802,
    "历史回放   ·   4 个采集会话   ·   24 帧原生深度   ·   同布局与头部姿态",
    color="#486078",
)
r = load(ROOT / "v004_verified.json")
e = r["errors"]
a, b = ax
x = np.arange(5)
for i, (name, keys, color) in enumerate(
    [
        ("固定高度", ["flat", "flat_mm"], "#A7B7C6"),
        ("倾斜平面", ["frozen", "tilted_mm"], "#087F80"),
    ]
):
    vals = [e["alternating"][keys[0]]["p95"]] + [
        e[k][keys[1]]["p95"] for k in ["near", "far", "left", "right"]
    ]
    bars = a.bar(x + 0.19 * (2 * i - 1), vals, width=0.37, label=name, color=color)
    a.bar_label(bars, fmt="%.2f", size=8, padding=2)
a.set_xticks(x, ["交错留出", "近端", "远端", "左侧", "右侧"])
a.legend(ncol=2, loc="upper left", frameon=False)
a.set_ylim(0, 5)
a.set_ylabel("桌面留出区域残差 P95  /  mm")
for j, key in enumerate(["long_5", "short_6", "post_3", "post_4"]):
    q = np.median([z["height_quantiles_mm"][key] for z in r["rows"]], axis=0)
    b.vlines(j, q[0], q[2], color="#87B9C1", lw=8)
    b.scatter(
        j, q[1], c="#086675", s=53, zorder=4, label="深度中位数" if j == 0 else None
    )
    b.hlines(
        20 if j < 2 else 38,
        j - 0.25,
        j + 0.25,
        color="#BD6139",
        lw=2,
        label="名义尺寸" if j == 0 else None,
    )
    b.text(j, q[0] - 1.8, "%.2f" % q[1], ha="center", color="#285164")
b.set_ylim(12, 44)
b.set_xlim(-0.45, 3.45)
b.set_xticks(range(4), ["长板", "短板", "木柱 3", "木柱 4"])
b.set_ylabel("物体相对桌面的高度  /  mm")
b.legend(loc="upper left", frameon=False, ncol=2)
for c in ax:
    c.spines[:].set_visible(False)
    c.set_axisbelow(True)
    c.grid(axis="y", color="#E2E9F1")
    c.tick_params(length=0, pad=6)
f.text(
    0.055,
    0.064,
    "左图用后 3 个会话检验，各整区独立留出。右图竖线为物体内部深度的 P10 至 P90，按帧汇总。两项均未验证指腹绝对高度。",
    size=9,
    color="#455A6C",
)
f.savefig(ROOT / "v004_height.png")
