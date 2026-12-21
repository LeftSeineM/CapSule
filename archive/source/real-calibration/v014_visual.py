from v014_check import *
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams.update({"font.family": "Microsoft YaHei", "axes.unicode_minus": False})
fig, axs = plt.subplots(1, 3, figsize=(13, 4.8), dpi=118, facecolor="#102435")
fig.subplots_adjust(left=0.025, right=0.975, bottom=0.24, top=0.756, wspace=0.06)
fig.text(
    0.025,
    0.89,
    "65 号  /  三个摆位的棋盘角点实测",
    size=18,
    weight="bold",
    color="white",
)
fig.text(
    0.027,
    0.806,
    "青色圆点用于估计姿态，橙色十字只做检验。每个摆位各取一帧显示。",
    color="#a4c9d4",
    size=11,
)
for i, k in enumerate("ABC"):
    a = load(ROOT / f"v014_board_{k}.json")
    s = a["summary"]
    u = np.array(a["details"][0]["uv"])
    ax = axs[i]
    im = rgb(raw_burst(S / a["source"])[0][0][-1]["head"])
    ax.imshow(im[:, :, ::-1])
    x, y = u.mean(0)
    ax.set_xlim(x - 178, x + 178)
    ax.set_ylim(y + 123, y - 123)
    ax.axis("off")
    ax.scatter(*u[use].T, s=22, c="#00d9bc", edgecolor="#004144", lw=0.6)
    ax.scatter(*u[~use].T, s=44, c="#ff7828", marker="+", lw=1.8)
    xx = 0.028 + i * 0.322
    fig.text(
        xx,
        0.186,
        ["A   中央", "B   左侧", "C   右侧留出检验"][i]
        + "    ·    "
        + str(s["valid"])
        + " 帧通过同步",
        color="white",
        size=11,
        weight="bold",
    )
    fig.text(
        xx,
        0.121,
        "角点重投影 P95   %.2f px" % s["median_p95_px"],
        color="#a4c9d4",
        size=10,
    )
fig.text(
    0.025,
    0.03,
    "每帧 27 点拟合、27 点留出，图中数值为各帧 P95 的中位数。它衡量图像内部一致性，不能作为机械臂绝对定位精度。",
    color="#c9dbe6",
    size=9,
)
fig.savefig(ROOT / "v014_corners.png")
from v014_validate import *
from matplotlib.colors import ListedColormap, BoundaryNorm
from matplotlib.patches import Patch, Polygon


def load_report():
    r = load(ROOT / "v014_validation.json")
    d = r["stages"]["D"]
    p = S / d["data"]
    m = read(ROOT / "v014_markerless.npz")
    ts, dep, j, imgs = raw_burst(p)[0][-1]
    anchor = d["plank"]
    xy = anchor["xy_mm"]
    axis = np.array(anchor["axis"])
    perp = np.r_[axis[1], -axis[0]]
    corners = np.array(
        [
            xy
            + v * axis * anchor["dims_mm"][0] / 2
            + u * perp * anchor["dims_mm"][1] / 2
            for u, v in [(1, 1), (1, -1), (-1, -1), (-1, 1)]
        ]
    )
    return r, m, j, rgb(imgs["head"])[:, :, ::-1], corners


def plot_map():
    r, m, j, im, q = load_report()
    ink = "#142f44"
    teal = "#00857c"
    orange = "#bf5216"
    fig = plt.figure(figsize=(13, 8.2), dpi=125, facecolor="#f2f6f9")
    fig.text(
        0.037,
        0.931,
        "65 号  /  撤掉棋盘后的桌面实测",
        fontsize=19,
        color=ink,
        weight="bold",
    )
    fig.text(
        0.039,
        0.883,
        "世界坐标使用毫米    ·    X 向前、Y 向左    ·    单格 5 × 5 mm    ·    仅用于测量，缺测区域不作空闲判定",
        color="#47627a",
        fontsize=11,
    )
    a = fig.add_axes([0.038, 0.505, 0.50, 0.333])
    a.imshow(im)
    a.axis("off")
    points = np.c_[q, design(q) @ m["plane"] + 20]
    uv = pix(points, j)
    a.add_patch(Polygon(uv, fc="none", ec="#00f7c5", lw=1.8))
    a.set_title(
        "01    真实头部图像    /    青色为板边估计",
        fontsize=11,
        loc="left",
        pad=8,
        color=ink,
    )
    for ix, (xx, yy) in enumerate([(540, 0), (840, 0), (865, 0)]):
        z = design(np.array([[xx, yy]])) @ m["plane"] + (0 if not ix else 20)
        u, v = pix(np.array([[xx, yy, z[0]]]), j)[0]
        a.scatter(
            u, v, color=["#00857c", "#a94314", "#455b7a"][ix], s=38, edgecolor="white"
        )
        a.annotate(
            ["A", "B", "C"][ix],
            xy=(u, v),
            xytext=(u + [-55, 68, -71][ix], v + [25, 46, -33][ix]),
            ha="center",
            va="center",
            fontsize=10,
            weight="bold",
            bbox=dict(boxstyle="circle", fc="#142f44", ec="white"),
            color="white",
            arrowprops=dict(arrowstyle="-", color="#142f44", lw=1.4),
        )
    a = fig.add_axes([0.55, 0.514, 0.415, 0.314])
    a.axis("off")
    a.text(0, 1.035, "02    脚本查询示例", fontsize=11, weight="bold", color=ink)
    for i, (x, y, txt) in enumerate(
        [(540, 0, "白桌"), (840, 0, "长板区域"), (865, 0, "缺测")]
    ):
        v = query(m, x, y)
        yy = 0.76 - i * 0.286
        a.text(
            0,
            yy,
            "ABC"[i],
            color="white",
            weight="bold",
            ha="center",
            va="center",
            bbox=dict(
                boxstyle="circle,pad=.4", fc=[teal, orange, "#506276"][i], ec="none"
            ),
        )
        a.text(
            0.075,
            yy + 0.045,
            f"{txt}   ({x}, {y})",
            color=ink,
            fontsize=12,
            weight="bold",
        )
        a.text(
            0.075,
            yy - 0.078,
            "平面 %.1f mm    实测表面 %s"
            % (
                v["plane_z_mm"],
                (
                    "%.1f mm" % v["surface_z_mm"]
                    if v["surface_z_mm"] is not None
                    else "未知"
                ),
            ),
            color="#36546b",
            fontsize=10,
        )
        a.axhline(yy - 0.146, c="#d4dfe7")
    xlim = [600, -600, 350, 950]
    z = m["status"]
    for i in [0, 1]:
        a = fig.add_axes([0.055 + 0.489 * i, 0.147, 0.406, 0.272])
        a.set_title(
            ["03    表面相对桌面的高度", "04    哪些地方有可靠读数"][i],
            loc="left",
            pad=10,
            fontsize=11,
            color=ink,
        )
        if not i:
            masked = np.ma.masked_where(~np.isin(z, [1, 2]), m["delta"])
            cmap = plt.colormaps["viridis"].copy()
            cmap.set_bad("#d9e2e9")
            imap = a.imshow(
                masked[:, ::-1],
                extent=xlim,
                origin="lower",
                aspect="auto",
                cmap=cmap,
                vmin=-4,
                vmax=42,
                interpolation="nearest",
            )
            bar = fig.colorbar(
                imap,
                cax=fig.add_axes([0.468, 0.15, 0.009, 0.266]),
                ticks=[0, 10, 20, 30, 40],
            )
            bar.ax.tick_params(labelsize=8, length=0)
            bar.outline.set_visible(False)
        else:
            colors = ["#d9e2e9", "#4daba4", "#ec8948", "#5d6fb3", "#bd5761", "#294055"]
            a.imshow(
                z[:, ::-1],
                extent=xlim,
                origin="lower",
                aspect="auto",
                cmap=ListedColormap(colors),
                vmin=-0.5,
                vmax=5.5,
                interpolation="nearest",
            )
            a.legend(
                handles=[
                    Patch(color=c, label=l)
                    for c, l in zip(
                        colors, ["缺测", "桌面", "凸起", "低于平面", "混合", "高处遮挡"]
                    )
                ],
                ncol=6,
                loc="upper center",
                bbox_to_anchor=(0.48, -0.15),
                fontsize=8,
                frameon=False,
                handlelength=0.9,
                columnspacing=0.9,
            )
        a.add_patch(
            Polygon(
                q[:, [1, 0]],
                facecolor="none",
                ec="#f81c50" if i == 0 else "#142f44",
                lw=1.25,
                ls="--",
            )
        )
        a.set_xticks([600, 400, 200, 0, -200, -400, -600])
        a.set_ylabel("X  /  mm", fontsize=9)
        a.tick_params(axis="both", length=0, labelsize=8)
        a.spines[:].set_visible(False)
    fig.text(
        0.054,
        0.061,
        "横轴 Y（mm）   ·   左图色条单位 mm   ·   虚线为彩色轮廓推算的长板顶面，未填补缺测深度。",
        color="#47627a",
        fontsize=9,
    )
    fig.savefig(ROOT / "v014_map.png")
    plt.close(fig)


if __name__ == "__main__":
    plot_map()
