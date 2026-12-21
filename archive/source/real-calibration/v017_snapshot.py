"""Render one archived, stationary burst. No network, actuation or interpolation."""

from v014_validate import raw_burst, object_stats, ROOT, read, build, SN, query, rgb
from pathlib import Path
from datetime import datetime, timezone, timedelta
import hashlib, json, zipfile, tempfile
import numpy as np
import matplotlib as mpl

mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.patches import Polygon
import base64


def out(k):
    return ROOT / ("v017_" + k)


def convert(a):
    return np.asarray(a).tolist()


def render(p):
    rows, meta = raw_burst(p)
    m = read(p / "map.npz")
    fresh = build(SN, [r[:3] for r in rows])
    for k in m:
        np.testing.assert_equal(m[k], fresh[k])
    o = object_stats(rows, m)
    t, d, j, f = rows[-1]
    date = datetime.fromtimestamp(t, timezone(timedelta(hours=8))).strftime(
        "%Y-%m-%d   %H:%M:%S"
    )
    out("head.jpg").write_bytes(f["head"])
    out("map.npz").write_bytes((p / "map.npz").read_bytes())
    h = np.median([r["height_p10_p50_p90_mm"][1] for r in o["rows"]])
    counts = np.bincount(m["status"].ravel(), minlength=6)
    diag = dict(
        china_time=date,
        sn=SN,
        source="desk65_f0cac68639ed",
        version=str(m["version"]),
        samples=meta,
        plane=m["plane"],
        center_span_mm=np.ptp(m["planes"][:, 2]),
        lift_m=j["lift_joint"],
        cells=dict(
            zip(["unknown", "table", "raised", "below", "mixed", "occluded"], counts)
        ),
        plank=o,
        median_of_depth_medians_mm=h,
        absolute_accuracy_mm=None,
        authorized_motion=False,
    )
    out("stats.json").write_text(
        json.dumps(diag, default=convert, indent=2, allow_nan=False), encoding="utf8"
    )
    ink = "#112b41"
    muted = "#415d73"
    gray = "#d2dbe2"
    mpl.rcParams.update(
        {
            "font.family": "Microsoft YaHei",
            "text.color": ink,
            "axes.labelcolor": muted,
            "xtick.color": muted,
            "ytick.color": muted,
            "axes.edgecolor": "#b9c7d1",
            "font.size": 11,
            "axes.unicode_minus": False,
        }
    )
    fig = plt.figure(figsize=(14, 11), dpi=120, facecolor="#f8fafc")

    def label(x, y, s, size=12, col=ink, bold=False):
        fig.text(
            x,
            y,
            s,
            fontsize=size,
            color=col,
            weight="bold" if bold else "normal",
            va="center",
        )

    label(0.037, 0.963, "65 号   /   白桌深度与高度", 23, ink, True)
    label(
        0.627,
        0.96,
        f"{date}   北京时间    ·    升降 {j['lift_joint']*100:.1f} cm",
        11,
        muted,
    )
    label(0.037, 0.909, "01    头部彩色实拍", 14, ink, True)
    label(0.535, 0.909, "02    相机光轴深度", 14, ink, True)
    ax = fig.add_axes([0.037, 0.564, 0.46, 0.329])
    ax.axis("off")
    ax.imshow(rgb(f["head"])[:, :, ::-1])
    ax = fig.add_axes([0.535, 0.564, 0.417, 0.329])
    ax.axis("off")
    cm = mpl.colormaps["magma_r"].copy()
    cm.set_bad(gray)
    im = ax.imshow(
        np.ma.masked_equal(d, 0), cmap=cm, vmin=250, vmax=1350, interpolation="nearest"
    )

    def bar(im, rect, ticks):
        cb = fig.colorbar(
            im, cax=fig.add_axes(rect), orientation="horizontal", ticks=ticks
        )
        cb.outline.set_visible(False)
        cb.ax.tick_params(length=2, labelsize=10)

    bar(im, [0.542, 0.543, 0.393, 0.012], [250, 500, 750, 1000, 1350])
    label(
        0.037,
        0.536,
        f"原图 1280 × 720     /     四路同步检查通过 {len(rows)} 组，共采集 {len(meta)} 组",
        11,
        muted,
    )
    label(0.037, 0.505, "双臂保持静止，画面中后方为本次测量的长板。", 11, muted)
    label(0.542, 0.494, "单位 mm，浅色近、深色远，灰色为无读数。", 10, muted)
    label(0.037, 0.45, "03    俯视高度网格", 14, ink, True)
    label(
        0.235,
        0.45,
        "每格 5 mm    ·    上方远离机器人    ·    虚线为彩色图估计的长板轮廓",
        11,
        muted,
    )
    ax = fig.add_axes([0.078, 0.081, 0.55, 0.35])
    cm = LinearSegmentedColormap.from_list(
        "relative",
        [
            (0, "#214671"),
            (0.13, "#167886"),
            (0.28, "#5fb7b0"),
            (0.51, "#ffe180"),
            (0.69, "#ffa544"),
            (1, "#da4225"),
        ],
    )
    cm.set_bad(gray)
    z = np.ma.masked_where(~np.isin(m["status"], [1, 2]), m["delta"])
    im = ax.imshow(
        z[:, ::-1],
        extent=[600, -600, 350, 950],
        origin="lower",
        cmap=cm,
        vmin=-6,
        vmax=40,
        interpolation="nearest",
    )
    corners = np.median([r["corners_xy_mm"] for r in o["rows"]], axis=0)
    ax.add_patch(
        Polygon(
            corners[:, ::-1], closed=True, fill=False, edgecolor=ink, lw=1.4, ls="--"
        )
    )
    ax.set_xticks(np.arange(600, -601, -200))
    ax.set_yticks(np.arange(350, 951, 100))
    ax.set_xlabel("左右 Y  (mm)")
    ax.set_ylabel("前向 X  (mm)")
    ax.grid(alpha=0.22, color="white", lw=0.7)
    label(0.674, 0.406, "长板高出当地桌面", 13, muted, True)
    label(0.674, 0.351, f"约 {h:.1f} mm", 27, ink, True)
    label(
        0.674,
        0.301,
        f"板内深度中位数范围   {min(r['height_p10_p50_p90_mm'][1] for r in o['rows']):.1f} – {max(r['height_p10_p50_p90_mm'][1] for r in o['rows']):.1f} mm",
        11,
        muted,
    )
    label(
        0.674,
        0.258,
        f"长板框内   {o['depth_raised_fraction']:.1%} 凸起    {o['depth_unknown_fraction']:.1%} 缺测",
        11,
        ink,
    )
    label(0.674, 0.213, "相对桌面高度  (mm)", 12, ink, True)
    bar(im, [0.678, 0.178, 0.26, 0.016], [-6, 0, 10, 20, 30, 40])
    label(0.674, 0.113, "灰色为缺测、遮挡、低洼或混合读数。", 10, muted)
    label(0.674, 0.083, "未补洞。格宽不代表抓取精度。", 10, muted)
    fig.savefig(out("overview.png"))
    plt.close(fig)
    src = (ROOT / "v014_explorer.py").read_text(encoding="utf8")
    html = src.split('html = """', 1)[1].split('"""', 1)[0]
    values = {
        k: np.where(np.isfinite(m[k]), np.round(m[k], 3), -9999)[::-1, ::-1]
        .ravel()
        .tolist()
        for k in ["status", "z", "mad", "n", "table", "delta"]
    }
    values["p"] = m["plane"].tolist()
    assert all(
        query(m, x, 0, 5)["status"] == kind
        for x, kind in [(540, "table"), (840, "raised"), (865, "unknown")]
    )
    html = (
        html.replace(
            "D=DATA", "D=" + json.dumps(values, separators=(",", ":"), allow_nan=False)
        )
        .replace("v014   /   离线快照", "v017   /   " + date + " 北京时间")
        .replace(" / 6'", " / " + str(len(rows)) + "'")
        .replace("paint('type');choose(540,0)", "paint('height');choose(840,0)")
    )
    html = (
        html.split("<details>")[0]
        + '<details open><summary>拍摄与测量对照</summary><img src="data:image/png;base64,'
        + base64.b64encode(out("overview.png").read_bytes()).decode()
        + '"></details></main><script>'
        + html.split("<script>")[1]
    )
    html = html.replace(
        "const z=k==='height'?(D.delta[i]+4)/46:D.mad[i]/3;c='hsl('",
        "const z=k==='height'?(D.delta[i]+6)/46:D.mad[i]/3;c=k==='height'?palette[Math.max(0,Math.min(255,Math.round(z*255)))]:'hsl('",
    )
    palette = [mpl.colors.to_hex(cm(float(i) / 255)) for i in range(256)]
    html = (
        html.replace(
            "function paint(k){",
            "const palette=" + json.dumps(palette) + ";function paint(k){",
        )
        .replace("蓝 −4 至红 +42 mm", "蓝 −6 至红 +40 mm")
        .replace(
            "#2966c0,#29bc3b,#c34729",
            "' + (k==='height'?palette.join(','):'#2966c0,#29bc3b,#c34729') + '",
        )
    )
    out("explorer.html").write_text(html, encoding="utf8")


if __name__ == "__main__":
    archive = out("frames.zip")
    if not archive.exists():
        source = ROOT.parents[1] / ".tmp/height65_dec19/desk65_f0cac68639ed"
        assert (source / "map.npz").exists()
        with zipfile.ZipFile(archive, "x", zipfile.ZIP_DEFLATED) as z:
            for item in sorted(source.iterdir()):
                z.write(item, item.name)
    with tempfile.TemporaryDirectory() as temp, zipfile.ZipFile(archive) as z:
        assert z.testzip() is None
        z.extractall(temp)
        render(Path(temp))
    out("sha256.txt").write_text(
        "".join(
            hashlib.sha256(q.read_bytes()).hexdigest() + "  " + q.name + "\n"
            for q in sorted(ROOT.glob("v017_*"))
            if q != out("sha256.txt")
        ),
        encoding="utf8",
    )
