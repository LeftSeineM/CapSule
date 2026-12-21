"""Render archived robot observations and quantitative results; no simulated imagery."""

from datasets import *
from cross_study import landmarks, VIEWS
from grid_study import collect, pose_groups
from align_multiview import head_pixels
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.lines import Line2D

font = "Microsoft YaHei"
plt.rcParams.update(
    {
        "font.family": font,
        "axes.unicode_minus": False,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.edgecolor": "#a6b5bb",
        "axes.labelcolor": "#324b58",
        "xtick.color": "#334a5a",
        "ytick.color": "#334a5a",
        "font.size": 11,
        "text.color": "#152d40",
        "axes.titlelocation": "left",
        "axes.titleweight": "bold",
        "axes.titlepad": 12,
        "axes.grid": False,
        "figure.facecolor": "#f9faf8",
        "axes.facecolor": "#f9faf8",
    }
)
RED = "#d7552c"
BLUE = "#2676b8"
GREEN = "#007e76"
GREY = "#6c8190"


def title(fig, t, sub):
    fig.text(0.04, 0.955, t, size=20, weight="bold", va="top")
    fig.text(0.04, 0.888, sub, fontsize=11, color="#445d68", va="top")


def finish(fig, path, footer):
    fig.text(0.04, 0.025, footer, fontsize=10, color="#445d68")
    fig.savefig(ROOT / path, dpi=145)
    plt.close(fig)


def cross():
    b = load(ROOT / "bundle_results.json")
    m = b["constants"]
    fig = plt.figure(figsize=(13, 7.4))
    title(
        fig,
        "右爪保持原位，换视角后估计为什么会变？",
        "同一停姿的左腕实拍与头部图像。用桌面固定物体估计相机位姿，指尖像素仅用于事后检验。",
    )
    grid = fig.add_gridspec(
        1,
        3,
        width_ratios=[1, 1, 1.2],
        left=0.04,
        right=0.97,
        bottom=0.22,
        top=0.78,
        wspace=0.09,
    )
    for i, k in enumerate(["view1", "view2", "head"]):
        ax = fig.add_subplot(grid[0, i])
        p, f = list(captures(k if i < 2 else "view1"))[-1]
        im = rgb(f["left" if i < 2 else "head"])
        ax.imshow(im[:, :, ::-1])
        if i < 2:
            (x, u), (y, v) = landmarks()
            pts = u[:, i + 1]
            test = v[:, i + 1]
            ax.scatter(*pts.T, s=32, marker="+", c="#1b63da", linewidths=1.6)
            ax.scatter(
                *test.T, s=40, facecolors="none", edgecolors="#00834e", linewidths=1.7
            )
            ax.set(xlim=(200, 520), ylim=(390, 50))
        else:
            for mode, col, mark in [("fk", RED, "x"), ("pnp", GREEN, "+")]:
                pt = np.array(b["results"]["2_" + mode]["tips"]["head_predicted_px"])
                ax.scatter(*pt.T, s=135, marker=mark, c=col, lw=2.5)
            ax.set(xlim=(677, 977), ylim=(673, 351))
        ax.scatter(
            *np.array(m[k]).T, s=148, facecolors="none", edgecolors="#ffe243", lw=2
        )
        ax.set_title(["左腕 · 第一视角", "左腕 · 第二视角", "头图 · 留出的指尖位置"][i])
        ax.set_axis_off()
    l = [
        Line2D(
            [],
            [],
            ls="",
            marker=marker,
            c=c,
            label=label,
            ms=10,
            mew=2,
            markerfacecolor="none",
        )
        for marker, c, label in [
            ("+", BLUE, "固定物体控制点"),
            ("o", GREEN, "留出木纹"),
            ("o", "#c19300", "指尖人工读数"),
            ("x", RED, "旧模型投影"),
            ("+", GREEN, "逐视角配准投影"),
        ]
    ]
    fig.legend(
        handles=l,
        loc="lower center",
        bbox_to_anchor=(0.5, 0.119),
        ncol=5,
        frameon=False,
    )
    fig.text(
        0.04,
        0.081,
        "两指重投影误差中位数   50.22 → 3.41 px     |     固定木纹三点   46.99 → 3.42 px",
        fontsize=13,
        weight="bold",
    )
    finish(
        fig,
        "cross.png",
        "两视角属于同一次实验。控制点含头图上的其他物体，绝对净空仍待独立量具验证。",
    )


def panel():
    g = load(ROOT / "grid_results.json")
    a = load(ROOT / "active_results.json")
    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    fig.subplots_adjust(
        top=0.79, bottom=0.12, hspace=0.69, wspace=0.24, left=0.08, right=0.96
    )
    title(
        fig,
        "换一组姿态后，标定还能用吗？",
        "上排为棋盘按姿态分组留出的像素误差。下排在每臂另留四组姿态，比较不同采样策略。",
    )
    for j, side in enumerate(["left", "right"]):
        ax = axes[0, j]
        v = g[side]["folds"]
        heat = np.array([[r[k] for r in v] for k in ["factory", "global_loo", "local"]])
        img = ax.imshow(
            np.log10(1 + heat), aspect="auto", vmin=0, vmax=1.85, cmap="YlGnBu"
        )
        for (i, k), p in np.ndenumerate(heat):
            ax.text(
                k,
                i,
                f"{p:.1f}",
                fontsize=7.8,
                ha="center",
                va="center",
                color="white" if p > 10 else "#142d44",
            )
        ax.set_yticks(range(3), ["原始", "跨姿态", "同图拟合"])
        ax.set_xticks(range(len(v)), range(1, len(v) + 1))
        ax.set_title(["左腕", "右腕"][j] + "  /  每组留出角点中位误差（px）")
        ax.set_xlabel("姿态组")
        ax = axes[1, j]
        arr = a[side]
        for label, y, c in [
            ("信息增益与距离成本", [r["median_px"] for r in arr["gain"]], GREEN),
            ("最远姿态", [r["median_px"] for r in arr["distance"]], BLUE),
            ("随机 20 次中位数", arr["random_median_px"], RED),
        ]:
            ax.plot([3, 4, 5, 6], y, "o-", c=c, label=label)
        ax.set_xticks([3, 4, 5, 6])
        ax.set_xlabel("用于辨识的姿态数")
        ax.set_ylabel("留出投影误差（px）")
        ax.set_title(["左腕", "右腕"][j] + "  /  选姿回放")
        ax.grid(axis="y", alpha=0.19)
        ax.legend(fontsize=8, frameon=False, loc="best")
    finish(
        fig,
        "grid.png",
        "同图拟合需要现场可见棋盘。左腕增加观测后误差反而上升，不能单凭信息增益升级模型。",
    )


def trajectory():
    t = load(ROOT / "twin_results.json")
    m = load(ROOT / "motion_results.json")
    fig, axs = plt.subplots(1, 2, figsize=(13, 6))
    fig.subplots_adjust(top=0.77, bottom=0.19, wspace=0.21, left=0.07, right=0.97)
    title(
        fig,
        "指令与回读存在差距，两台设备分别评估",
        "65 号为一次高位左臂上移日志的离散采样。85 号为木纹桌历史实验，前伸量由关节回算。",
    )
    x = axs[0]
    d = t["arms"]["left"]["traces"]["h2"]
    for n, c, txt in [
        ("ideal_q", BLUE, "理想跟随"),
        ("fit_q", GREEN, "加入等效时移"),
        ("observed_q", RED, "关节回读"),
    ]:
        z = np.array([fk(0, q)[0][2] for q in d[n]]) * 1000
        x.plot(d["t_s"], z - z[0], "o-", c=c, label=txt)
    x.set_xlabel("日志采样时间（秒）")
    x.set_ylabel("工具参考点上移（mm）")
    x.legend(frameon=False)
    x.grid(alpha=0.2)
    x.set_title("65 号 · 稀疏轨迹对照")
    x = axs[1]
    a = m["reference85"]
    v = np.array(
        [
            a["planned"],
            next(v["delta_mm"] for v in a["actual"] if v["name"] == "end"),
            a["actual"][-1]["delta_mm"],
        ]
    )
    for j, (name, c) in enumerate(
        [("目标", BLUE), ("回执时", GREEN), ("末次复核", RED)]
    ):
        bars = x.bar(np.arange(3) + (j - 1) * 0.26, v[j], 0.24, color=c, label=name)
        x.bar_label(bars, fmt="%.2f", fontsize=9, padding=3)
    x.set_xticks(range(3), ["前向 X", "横向 Y", "垂直 Z"])
    x.axhline(0, c=GREY, lw=0.8)
    x.set_ylim(-5.9, 6)
    x.legend(frameon=False, ncol=1)
    x.set_ylabel("位移（mm）")
    x.set_title("85 号 · 前伸 5 mm 的历史异常")
    finish(
        fig,
        "response.png",
        "等效时移来自同一会话的返回段。曲线止于最后一条采样记录，稳态精度与实际指腹位移仍需独立测量。",
    )


if __name__ == "__main__":
    cross()
    panel()
    trajectory()
