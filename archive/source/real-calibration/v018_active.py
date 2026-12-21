"""Post-run test for the two visible boards at the 65 observation pose. No device access."""

from v018_checked import *
from v002_plan import burst
from table65 import build
from datasets import decode_depth, load, fk
import matplotlib as mpl

mpl.use("Agg")
import matplotlib.pyplot as plt

L = P / "v018_live"


def paired(cam):
    # Both boards must be separately visible. In this layout the long plank is above the short one.
    im = cam.image
    color = im[:, :, 2].astype(float) - im[:, :, 0]
    points = []
    for th in [15, 19, 23]:
        _, labels, stats, _ = cv2.connectedComponentsWithStats(
            (color >= th).astype("uint8")
        )
        ids = [
            i
            for i, (x, y, w, h, n) in enumerate(stats)
            if x > 400
            and x + w < 640
            and y > 170
            and y + h < 480
            and w > 55
            and n > 600
        ]
        if len(ids) != 2:
            return None
        up, down = sorted(ids, key=lambda i: stats[i, 1])
        x, y, w, h, _ = stats[up]
        a, b, c, d, _ = stats[down]
        if w < 1.15 * c or b - y < 30 or min(x + w, a + c) - max(x, a) < 20:
            return None
        pts = []
        for i in [up, down]:
            yy, xx = np.where(labels == i)
            score = xx - 1.55 * yy
            ix = score >= score.max() - 2
            pt = np.array([np.median(xx[ix]), np.median(yy[ix])])
            try:
                checked_ray(cam, pt)
            except ValueError:
                return None
            pts.append(pt)
        points.append(pts)
    if np.max(np.ptp(points, axis=0)) > 6:
        return None
    return np.median(points, axis=0)


def evaluate(l):
    data = {}
    views = []
    for stage in ["initial", "look", "back", "reset"]:
        seq = burst(l / stage)
        m = build(
            SN,
            [
                (
                    x["frames"]["depth"]["stamp_s"],
                    decode_depth(f["depth"]),
                    x["state"]["positions"],
                )
                for x, f in seq
            ],
        )
        items = []
        for x, f in seq:
            j = x["state"]["positions"]
            p = plank(rgb(f["head"]), j, m["plane"])
            if not p:
                raise ValueError("no head reference")
            xy = p["corners_xy_mm"]
            cam = Wrist((rgb(f["left"]), j), "left")
            nominal = cam.project(xy * 0.001, (design(xy) @ m["plane"] + 20) * 0.001)
            previous = witness(cam.image, "left")
            pts = paired(cam)
            items.append(
                dict(
                    nominal=nominal,
                    previous=previous,
                    ends=pts,
                    xy=p["center_xy_mm"],
                    residual_px=(
                        np.linalg.norm(nominal[1] - pts[0]) if pts is not None else None
                    ),
                )
            )
        state = seq[-1][0]["state"]
        valid = [a["residual_px"] for a in items if a["ends"] is not None]
        data[stage] = dict(
            items=items,
            valid=len(valid),
            median_px=np.median(valid) if valid else None,
            center=np.median([a["xy"] for a in items], 0),
            state=state,
            fk_mm=fk(0, np.array(state["q"][:6]))[0] * 1000,
        )
        print(
            stage,
            len(valid),
            np.round(valid, 2),
            data[stage]["center"],
            data[stage]["fk_mm"],
        )
        views.append((cam.image, items[-1]))
    save(out("active.json"), data)
    mpl.rcParams.update({"font.family": "Microsoft YaHei", "text.color": "#132f43"})
    fig = plt.figure(figsize=(13, 6.0), dpi=110, facecolor="#f8fafc")
    fig.text(0.03, 0.924, "65 号    /    左腕换位实拍", fontsize=21, weight="bold")
    fig.text(0.64, 0.932, "空载高位观察     ·     双板保持原位", fontsize=13)
    for i, (im, v) in enumerate(views[:2]):
        ax = fig.add_axes([0.03 + 0.491 * i, 0.152, 0.448, 0.648])
        ax.imshow(im[:, :, ::-1])
        ax.axis("off")
        ax.set_title(
            ["起点    /    长板端头贴近右边界", "换位后    /    两块板端分开可见"][i],
            loc="left",
            fontsize=14,
            pad=10,
        )
        if v["ends"] is not None:
            for point, color in zip(v["ends"], ["#00f0cc", "#ffad16"]):
                ax.scatter(*point, facecolors="none", edgecolors=color, s=175, lw=2.8)
            ax.scatter(*v["nominal"][1], c="#ed2644", marker="x", s=100, lw=2.4)
    fig.text(0.03, 0.087, "绿圈为长板，橙圈为短板，红叉为原始投影。", fontsize=12)
    fig.text(
        0.52,
        0.087,
        "长板轮廓检出  %d / 5  →  %d / 5     ·     投影残差中位数  %.1f px"
        % (data["initial"]["valid"], data["look"]["valid"], data["look"]["median_px"]),
        fontsize=12,
    )
    fig.savefig(out("active.png"))
    plt.close(fig)


if __name__ == "__main__":
    if out("evidence.zip").exists():
        with tempfile.TemporaryDirectory() as tmp, zipfile.ZipFile(
            out("evidence.zip")
        ) as z:
            z.extractall(tmp)
            evaluate(Path(tmp) / "v018_live")
    else:
        evaluate(L)
