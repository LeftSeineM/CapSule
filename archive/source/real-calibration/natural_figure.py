from figures import *
from markerless import silhouette, vertices
from matplotlib.lines import Line2D


def run():
    report = load(ROOT / "markerless_results.json")
    evaluations = load(ROOT / "heldout_results.json")
    fig = plt.figure(figsize=(13.8, 8.7))
    title(
        fig,
        "白桌无棋盘定位  /  用周围物体校正腕相机",
        "上排展示第一次侧视的自动轮廓拟合。下排另用 5 组历史布局检验，把长板的模型和图像区域都从拟合中移除。",
    )
    grid = fig.add_gridspec(
        2,
        2,
        left=0.08,
        right=0.968,
        bottom=0.115,
        top=0.815,
        wspace=0.22,
        hspace=0.43,
        height_ratios=[1.32, 1],
    )
    k = "view1"
    packet, images = list(captures(k))[-1]
    im = rgb(images["left"])
    a = wrist(packet["state"]["positions"])
    v = report["views"][k]
    b = Pose(v["origin"], v["R"])
    for j, (c, co, lab) in enumerate(
        [(a, "#ff6030", "名义运动学投影"), (b, "#00eac8", "依靠木块轮廓修正后")]
    ):
        ax = fig.add_subplot(grid[0, j])
        ax.set_title(lab)
        ax.imshow(im[:, :, ::-1])
        for key, obj in report["scene"].items():
            pts = silhouette(vertices(obj), c)
            if pts is None:
                continue
            uv = native_pixels(c, pts)
            use = (
                (uv[:, 0] >= 15)
                & (uv[:, 0] <= 620)
                & (uv[:, 1] > 10)
                & (uv[:, 1] < 470)
            )
            if use.sum() < 16:
                continue
            ax.plot(*uv[use].T, ".", color=co, ms=2.6)
        ax.set_xlim(180, 526)
        ax.set_ylim(325, 46)
        ax.set_axis_off()
    ax = fig.add_subplot(grid[1, 0])
    groups = [evaluations["by_group"][str(i)] for i in range(5)]
    axis = np.arange(5)
    for i, letter, col in [(0, "before_px", RED), (1, "after_px", GREEN)]:
        dat = [x[letter]["median"] if x[letter] else np.nan for x in groups]
        ax.bar(
            axis - 0.19 + i * 0.38, dat, 0.36, color=col, label=["修正前", "修正后"][i]
        )
    ax.text(3, 8, "无可用解", ha="center", color=GREY)
    ax.set_xticks(axis, ["布局 " + str(i + 1) for i in axis])
    ax.set_ylabel("长板边缘中位距离（px）")
    ax.legend(frameon=False, loc="upper right")
    ax.set_title("同一批可拟合姿态，留出整块长板")
    ax = fig.add_subplot(grid[1, 1])
    vals = [r["counts"].get("retained", 0) for r in groups]
    totals = [r["n"] for r in groups]
    ax.bar(axis, totals, color="#d5e1e8", label="全部姿态")
    ax.bar(axis, vals, color=BLUE, label="首轮通过")
    for i, (z, t) in enumerate(zip(vals, totals)):
        ax.text(i, t + 1, f"{z}/{t}", ha="center")
    ax.set_xticks(axis, ["布局 " + str(i + 1) for i in axis])
    ax.set_ylim(0, 55)
    ax.set_ylabel("去重单腕姿态数")
    ax.legend(frameon=False)
    ax.set_title("首轮覆盖 60 / 129，弱证据保留为缺测")
    finish(
        fig,
        "markerless.png",
        "误差为可见轮廓到目标分割边缘的像素距离。布局 4 的木块与长板出现连片，提高色差阈值后另找回 6 个开发样本。",
    )


if __name__ == "__main__":
    run()
