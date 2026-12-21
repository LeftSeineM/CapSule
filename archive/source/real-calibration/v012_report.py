"""Offline report. No actuator output. Points are ordered by group, then left/right."""

from v012_planes import *
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import shutil

plt.rcParams.update(
    {"font.family": "Microsoft YaHei", "font.size": 10, "axes.unicode_minus": False}
)
ink = "#14344B"
teal = "#077D78"
rust = "#BC511E"
gray = "#526878"


def extra(r):
    rows = r["points"]
    dep = np.array(r["depth_plane"])
    gp = np.array(r["depth_by_pair"])
    old = np.array(r["old_plane"])
    m = np.array([p["lowest"] for p in rows])
    t = np.array([p["xyz"] for p in rows])
    s = np.tile([1, -1], 7)
    idx = np.arange(14) // 2
    J = np.array(r["exploratory_jacobian_mm_per_rad"])
    A = np.c_[np.ones(14) * 8, s * 5, J[:, 1:3] * 0.01]

    def pred(train, test, ref):
        y = m[:, 2] - design(m) @ ref
        c = np.linalg.solve(A[train].T @ A[train] + np.eye(4), A[train].T @ y[train])
        return y[test] - A[test] @ c

    def metrics(e):
        a = e.reshape(-1, 2)
        return dict(
            **stats(e),
            points_le5=int((abs(e) <= 5).sum()),
            pairs_le5=int((abs(a) <= 5).all(1).sum()),
            left_right_difference_mm=a[:, 0] - a[:, 1],
            pair_difference_abs_mean=np.mean(abs(a[:, 0] - a[:, 1])),
            pair_difference_max=max(abs(a[:, 0] - a[:, 1])),
        )

    out = {}
    for k in [
        "finger_geometry",
        "raw_touch_plane",
        "J23",
        "lever_tilt_arm",
        "fixed_offset",
    ]:
        e = np.array([v["heldout"][k] for v in rows])
        out[k] = metrics(e)
    for k, ref in [("old_plane", old), ("depth_plane", dep)]:
        y = m[:, 2] - design(m) @ ref
        out[k] = dict(
            contact=metrics(y),
            normal_deg=np.degrees(np.arctan(np.linalg.norm(ref[:2]) / 100)),
        )
        e = np.zeros(14)
        for i in range(7):
            e[idx == i] = pred(idx != i, idx == i, ref)
        out[k]["J23"] = metrics(e)
    tests = {}
    for label, sets in [
        ("near_edge", [[0, 1, 2], [3, 4, 5, 6]]),
        ("tilt_families", [[0, 6], [1, 2, 3, 4], [5]]),
    ]:
        err = np.zeros(14)
        for group in sets:
            test = np.isin(idx, group)
            ref = np.median(gp[~np.isin(np.arange(7), group)], axis=0)
            err[test] = pred(~test, test, ref)
        tests[label] = dict(
            summary=metrics(err), groups=[[j + 1 for j in z] for z in sets], errors=err
        )
    out["stress"] = tests
    out["normal_deg"] = {
        k: float(np.degrees(np.arctan(np.linalg.norm(r[k][:2]) / 100)))
        for k in ("old_plane", "depth_plane", "touch_plane", "mesh_plane")
    }
    out["lever_correlation"] = np.corrcoef(
        [v["lever_mm"] for v in rows], [v["finger_above_mm"] for v in rows]
    )[0, 1]
    out["signed_diff_two_depth_planes"] = design(t) @ (dep - old)
    out["no_motion"] = True
    out["absolute_xyz_mm"] = None
    out["approved_for_release"] = False
    out["window"] = {
        "x_mm": [float(min(t[:, 0])), float(max(t[:, 0]))],
        "y_mm": [float(min(t[:, 1])), float(max(t[:, 1]))],
    }
    save(ROOT / "v012_summary.json", out)
    print(
        "stress",
        [
            (k, round(a["summary"]["p95"], 2), a["summary"]["points_le5"])
            for k, a in tests.items()
        ],
    )
    print(
        "old sensitivity",
        out["old_plane"]["J23"]["p95"],
        "J23 pair diff",
        out["J23"]["pair_difference_abs_mean"],
    )
    print(
        "historical difference",
        np.round(
            np.percentile(abs(out["signed_diff_two_depth_planes"]), [50, 95, 100]), 3
        ),
    )
    return out


def export(r):
    with (ROOT / "v012_points.csv").open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "组号",
                "机械臂",
                "接触标注",
                "TCP_X_mm",
                "TCP_Y_mm",
                "TCP_Z_mm",
                "倾斜角_deg",
                "指爪最低点X_mm",
                "指爪最低点Y_mm",
                "指爪最低点Z_mm",
                "深度平面在TCP的Z_mm",
                "旧模型在TCP的Z_mm",
                "TCP偏高_mm",
                "最低点偏高_mm",
                "整组留出未校正_mm",
                "整组留出姿态校正后_mm",
                "整组留出直接拟合平面残差_mm",
                "深度样本凸包内",
                "原始外力Z中位数_单位未标定",
                "原始关节最大跨度_rad",
                "来源",
            ]
        )
        for v in r["points"]:
            h = v["heldout"]
            values = [
                *v["xyz"],
                v["tilt_deg"],
                *v["lowest"],
                v["depth_z_mm"],
                v["frozen_z_mm"],
                v["tcp_above_mm"],
                v["finger_above_mm"],
                h["finger_geometry"],
                h["J23"],
                h["raw_touch_plane"],
            ]
            writer.writerow(
                [
                    v["group"],
                    "左" if v["arm"] == "left" else "右",
                    "用户确认接触白桌",
                    *[round(val, 3) for val in values],
                    "是" if v["in_hull"] else "否",
                    round(v["wrench"][2], 3),
                    round(v["span_rad"], 7),
                    f"v011_pair{v['group']:02}_raw.zip",
                ]
            )
    save(
        ROOT / "v012_contact_labels.json",
        dict(
            serial=SN,
            annotation="用户确认七组左右夹指均接触白桌。没有单独的首次接触时刻、接触力标定或独立位置计量。",
            raw_unchanged=True,
            records=r["prior_annotation"],
        ),
    )


def draw(r):
    rows = r["points"]
    x = np.array([v["xyz"] for v in rows])
    a = np.array([v["finger_above_mm"] for v in rows])
    err = np.array([v["heldout"]["J23"] for v in rows])
    l = np.array([v["lever_mm"] for v in rows])
    fig, axes = plt.subplots(1, 2, figsize=(13.0, 5.8), dpi=136, facecolor="#f6f8fb")
    fig.subplots_adjust(left=0.075, right=0.965, top=0.755, bottom=0.21, wspace=0.235)
    fig.text(
        0.048,
        0.902,
        "七组触桌测量    /    直接拟合会把末端偏差算成桌面倾斜",
        weight="bold",
        size=18,
        color=ink,
    )
    fig.text(
        0.05,
        0.826,
        "65 号白桌   ·   14 个用户确认接触点   ·   21 帧深度   ·   升降柱 500 mm",
        color=gray,
        size=11,
    )
    p, q = axes
    xx = np.linspace(420, 910, 100)
    M = design(np.c_[xx, np.zeros(len(xx))])
    for key, c, style, name in [
        ("touch_plane", rust, "-", "关节回算点拟合"),
        ("old_plane", gray, "--", "旧深度模型"),
        ("depth_plane", teal, "-", "本次深度平面"),
    ]:
        p.plot(xx, M @ r[key], ls=style, lw=2, c=c, label=name)
    for j, (s, c, mark) in enumerate([("左", teal, "o"), ("右", "#4767A3", "s")]):
        p.scatter(x[j::2, 0], x[j::2, 2], s=27, c=c, marker=mark, zorder=4)
        for i in range(j, 14, 2):
            p.annotate(
                str(1 + i // 2) + s,
                x[i, [0, 2]],
                xytext={
                    10: (-20, 7),
                    13: (-8, 7),
                    1: (8, 10),
                    6: (-9, 9),
                    7: (7, -21),
                    4: (4, 4),
                    5: (5, -13),
                }.get(i, (4, 4 if j == 0 else -12)),
                textcoords="offset points",
                fontsize=8,
                color=ink,
            )
    p.set_xlim(410, 945)
    p.set_ylim(740, 816)
    p.set_xlabel("向前距离 X（mm）")
    p.set_ylabel("机器人坐标系高度 Z（mm）")
    p.legend(frameon=False, loc="upper left", fontsize=9)
    # Shift labels only for readability, keep measurement coordinates unchanged.
    q.axhspan(-5, 5, color="#E2F3ED")
    for j, (s, c, m) in enumerate([("左", teal, "o"), ("右", "#4767A3", "s")]):
        xpos = np.arange(1, 8) + (j - 0.5) * 0.24
        q.scatter(xpos, err[j::2], marker=m, color=c, label=s + "臂", s=43, zorder=4)
        for u, v in zip(xpos, err[j::2]):
            q.text(
                u + (-0.055 if j == 0 else 0.055),
                v + (0.7 if v >= 0 else -1.25),
                f"{v:+.1f}",
                ha="center",
                color=c,
                fontsize=8,
            )
    q.axhline(0, color="#768895", lw=0.9)
    q.set_xticks(np.arange(1, 8))
    q.set_ylim(-11.7, 12.9)
    q.set_xlabel("整组留出的组号")
    q.set_ylabel("姿态模型校正后仍偏高的距离（mm）")
    q.legend(loc="upper center", ncol=2, frameon=False, bbox_to_anchor=(0.5, 1.03))
    for ax in axes:
        ax.grid(axis="y", color="#e3eaf1")
        ax.spines[:].set_visible(False)
        ax.set_axisbelow(True)
        ax.tick_params(length=0, pad=5)
    fig.text(
        0.06,
        0.072,
        "左图对比 Y = 0 的平面截线，散点为各自实际 Y 处的工具中心。右图每次用另外六组建模，绿色区为 ±5 mm。",
        color=gray,
    )
    fig.text(
        0.06,
        0.031,
        "正值表示接触时仍被估在桌面上方。第 1–3 组 位于深度拟合覆盖范围之外。所有数值仅供离线诊断。",
        color=gray,
    )
    fig.savefig(ROOT / "v012_overview.png")
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(10.5, 6), dpi=130, facecolor="#f6f8fb")
    fig.subplots_adjust(left=0.105, right=0.97, top=0.78, bottom=0.18)
    fig.text(
        0.065,
        0.899,
        "从上方看    /    夹指已碰桌时，模型还差多少毫米？",
        color=ink,
        size=16,
        weight="bold",
    )
    fig.text(
        0.067,
        0.831,
        "横轴向右为机器人右侧，纵轴向上为远端。标注为组号、手臂、最低点的有符号高度差。",
        color=gray,
    )
    ax.set_xlim(685, -685)
    ax.set_ylim(365, 965)
    for k in range(7):
        ax.plot(
            [z["lowest"][1] for z in rows[2 * k : 2 * k + 2]],
            [z["lowest"][0] for z in rows[2 * k : 2 * k + 2]],
            color="#d3dce6",
            zorder=1,
            lw=1,
        )
    for i in range(14):
        c = teal if abs(a[i]) <= 5 else ("#bc5628" if abs(a[i]) >= 20 else "#4767a3")
        ax.scatter(
            rows[i]["lowest"][1],
            rows[i]["lowest"][0],
            s=90,
            edgecolors=c,
            facecolors=c if rows[i]["in_hull"] else "white",
            lw=2,
            zorder=3,
        )
        label = str(i // 2 + 1) + ("左" if i % 2 == 0 else "右") + "  " + f"{a[i]:+.1f}"
        dx, dy = {
            0: (8, 5),
            1: (-8, 9),
            2: (6, 7),
            3: (-8, 9),
            4: (7, 7),
            5: (-9, 9),
            6: (7, -14),
            7: (-7, -14),
            8: (7, 7),
            9: (-7, 8),
            10: (8, -13),
            11: (-8, -12),
            12: (7, -13),
            13: (-6, 10),
        }[i]
        ax.annotate(
            label,
            (rows[i]["lowest"][1], rows[i]["lowest"][0]),
            xytext=(dx, dy),
            textcoords="offset points",
            ha="left" if dx > 0 else "right",
            fontsize=10,
            color=c,
            weight="bold",
        )
    ax.set_xlabel("Y（mm）")
    ax.set_ylabel("X（mm）")
    ax.grid(color="#edf0f4")
    ax.spines[:].set_visible(False)
    ax.set_axisbelow(True)
    ax.tick_params(length=0, pad=6)
    fig.text(
        0.067,
        0.042,
        "实心点位于桌面深度样本凸包内，空心点为平面外推。连线表示同时采集，不代表运动轨迹。",
        color=gray,
    )
    fig.savefig(ROOT / "v012_map.png")
    plt.close(fig)


if __name__ == "__main__":
    r = load(ROOT / "v012_planes.json")
    extra(r)
    export(r)
    draw(r)
