from v014_check import *
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

plt.rcParams["font.family"] = "Microsoft YaHei"


def region(x, y, t, w=297, h=210):
    a = np.deg2rad(t)
    M = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    q = np.array([[h, w], [h, -w], [-h, -w], [-h, w]]) * 0.5 @ M.T + [x, y]
    u, v = (np.stack([X - x, Y - y], axis=-1) @ M).transpose(2, 0, 1)
    return q, (abs(u) < h / 2) & (abs(v) < w / 2)


def next_pos(tags):
    prev = tags[-1]
    m = read(ROOT / f"v014_scene{prev}.npz")
    entry = load(ROOT / "v014_inputs.json")
    _, _, j, f = raw_burst(S / entry[prev])[0][-1]
    im = rgb(f["head"])
    taken = np.zeros(SHAPE, bool)
    for k in tags:
        s = load(ROOT / f"v014_board_{k}.json")["summary"]
        x, y, z = s["center_mm"]
        taken |= region(x, y, s["plane_angle_deg"])[1]

    def project(q):
        return pix(np.c_[q, design(q) @ m["plane"]], j)

    out = []
    for xx in [535, 550, 565, 580, 595, 610]:
        for yy in [-195, -175, -155, -135, -115, 115, 135, 155, 175, 195]:
            for angle in [-18, -12, -8, 8, 12, 18]:
                q, mask = region(xx, yy, angle)
                uv = project(q)
                inner = region(xx, yy, angle, 206, 135)[1]
                h = np.bincount(m["status"][mask], minlength=6)
                if h[2] + h[3] > 0 or h[5] > 0 or np.max(uv[:, 1]) > 695:
                    continue
                frac = np.mean((m["status"][inner] == 1))
                new = ((~taken) & inner & (m["status"] == 1)).sum() / inner.sum()
                score = (
                    new
                    + 0.4 * frac
                    + 0.2 * h[1] / mask.sum()
                    - 0.06 * abs((angle + 12) / 12)
                )
                out.append((score, xx, yy, angle, h.tolist()))
    out.sort(reverse=True)
    save(ROOT / f"v014_after_{prev}_ranking.json", out)
    print(out[:4])
    if not out:
        return
    _, xx, yy, t, _ = out[0]
    q = project(region(xx, yy, t)[0])
    fig = plt.figure(figsize=(10.5, 7.15), dpi=110, facecolor="#102333")
    ax = fig.add_axes([0.018, 0.045, 0.964, 0.795])
    ax.imshow(im[:, :, ::-1])
    ax.add_patch(Polygon(q, facecolor="#00bf90", alpha=0.22))
    ax.add_patch(Polygon(q, fill=False, edgecolor="#00f2bd", lw=3))
    start, end = project(np.array([[x, y], [xx, yy]]))
    ax.annotate(
        "",
        xy=end,
        xytext=start,
        arrowprops=dict(arrowstyle="-|>", color="#004845", mutation_scale=22, lw=4),
    )
    ax.scatter(*end, marker="+", s=290, lw=3, color="#08e3b1")
    ax.axis("off")
    fig.text(
        0.035,
        0.922,
        "第三摆位  /  往画面右侧移动，长边朝绿框的方向",
        size=16,
        weight="bold",
        color="white",
    )
    fig.text(
        0.035,
        0.865,
        "以头部图像为准   ·   只需露出四角，不用精确对齐   ·   避开木块，保持双臂不动",
        size=10.5,
        color="#a6eddc",
    )
    fig.savefig(ROOT / "v014_next_C.png")


if __name__ == "__main__":
    next_pos("AB")
