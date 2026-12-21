"""Display validated measurements only. No hardware access."""

from datasets import *
import csv, shutil
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams.update(
    {"font.family": "Microsoft YaHei", "font.size": 10, "axes.unicode_minus": False}
)
S = W / ".tmp/height65_dec19"
r = load(ROOT / "v016_measured.json")
prior = load(ROOT / "v015_measured.json")
a = r["pairs"]
labels = ["左 D", "右 D", "左 E", "右 E"]
ink = "#16354b"
gray = "#435e74"
blue = "#276084"
teal = "#04796f"
orange = "#ba5025"


def metrics(a):
    err = np.array([[v[k]["err"] for v in a] for k in ["base", "changed"]])
    return dict(
        z_mm=np.mean(abs(err[:, :, 2]), axis=1),
        euclidean_mm=np.linalg.norm(err, axis=2).mean(axis=1),
        mae=np.mean(abs(err), axis=1),
    )


def numbers():
    full = metrics(a)
    b = {
        k: load(S / "v015_live" / k / "report.json")["reply"]["residual_by_axis_rad"]
        for k in ("LB", "RB", "LBdirect", "RBdirect")
    }
    p = {v["tag"]: v for v in prior["actions"]}
    look = [
        np.mean([abs(p[k]["err"][2]) for k in ks])
        for ks in [("LB", "RB"), ("LBdirect", "RBdirect")]
    ]
    c = np.array([v["independent"]["delta_xyz"] for v in a])
    k = np.array([np.subtract(v["changed"]["err"], v["base"]["err"]) for v in a])
    alt = []
    for v in a:
        m = v["independent"]
        alt.append(
            dict(
                pair=v["pair"],
                head_xyz_mm=m["delta_xyz"],
                accepted=m["accepted"],
                tracked=m["tracked"],
                p10_p90_mm=m["spread_z"],
                encoder_xyz_mm=np.subtract(v["changed"]["err"], v["base"]["err"]),
            )
        )
    return dict(
        version="v016 restricted high pose follow only",
        eligible_for_grasp=False,
        independent_tcp_accuracy_mm=None,
        endpoint=full,
        relative_camera=alt,
        mean_abs_z_disagreement_mm=np.mean(abs(c[:, 2] - k[:, 2])),
        z_fraction_improved=1 - full["z_mm"][1] / full["z_mm"][0],
        relative_3d_improved=1 - full["euclidean_mm"][1] / full["euclidean_mm"][0],
        joint_control=b,
        same_target_follow_error_z_mm=look,
    )


def graph():
    fig, axs = plt.subplots(1, 2, figsize=(12.8, 5.25), dpi=128, facecolor="#f3f7f9")
    fig.subplots_adjust(left=0.073, right=0.965, top=0.735, bottom=0.23, wspace=0.26)
    fig.text(
        0.05,
        0.89,
        "65 号  /  同一高位目标，补偿前后实际差多少？",
        size=18,
        color=ink,
        weight="bold",
    )
    fig.text(
        0.05,
        0.806,
        "新会话  ·  左右臂各两个目标  ·  D 先测原始，E 先测补偿  ·  误差统一对照原始目标",
        color=gray,
        size=11,
    )
    x = np.arange(4)
    for i, k in enumerate(["base", "changed"]):
        b = axs[0].bar(
            x + (i - 0.5) * 0.34,
            [abs(v[k]["err"][2]) for v in a],
            0.33,
            color=[blue, teal][i],
            label=["原始指令", "v016 补偿"][i],
        )
        axs[0].bar_label(b, fmt="%.2f", padding=2, fontsize=9)
    axs[0].set_ylim(0, 11.3)
    axs[0].set_ylabel("关节回算的目标高度偏差绝对值 / mm")
    ctrl = np.array([v["changed"]["err"][2] - v["base"]["err"][2] for v in a])
    actual = np.array([v["independent"]["delta_xyz"][2] for v in a])
    spread = np.array([v["independent"]["spread_z"] for v in a]).T
    axs[1].scatter(x - 0.09, ctrl, s=55, marker="s", label="工具中心回算", color=blue)
    axs[1].errorbar(
        x + 0.09,
        actual,
        yerr=[actual - spread[0], spread[1] - actual],
        fmt="o",
        capsize=4,
        color=orange,
        label="头部跟踪可见表面",
    )
    for i, yy in enumerate(actual):
        axs[1].text(i + 0.155, yy - 0.25, f"{yy:.2f}", color=orange, fontsize=9)
    axs[1].set_ylim(0, 12.6)
    axs[1].set_xlim(-0.45, 3.6)
    axs[1].set_ylabel("补偿相对原始位置的上移量 / mm")
    for ax in axs:
        ax.set_xticks(x, labels)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=6)
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#dce5ec")
        ax.legend(frameon=False, ncol=2, loc="upper center")
    fig.text(
        0.05,
        0.086,
        "右图由图像特征跟踪和原生深度得到，误差条为可见点变化的 P10–P90。表面特征不一定在工具中心。",
        color=gray,
        size=9.4,
    )
    fig.text(
        0.05,
        0.037,
        "42 次动作中含归位、撤回与换姿。此图只比较 4 对新目标。未测量近桌带载状态的绝对指尖精度。",
        color=gray,
        size=9.4,
    )
    fig.savefig(ROOT / "v016_results.png")


def summary():
    out = numbers()
    print(
        out["endpoint"],
        out["mean_abs_z_disagreement_mm"],
        out["z_fraction_improved"],
        out["relative_3d_improved"],
    )
    save(ROOT / "v016_summary.json", out)
    graph()
    for src, target in [
        ("v015_live/L1check", "v015_hover"),
        ("v016_live/HRE0", "v016_final"),
    ]:
        shutil.copyfile(S / src / "preview.jpg", ROOT / (target + ".jpg"))
    with (ROOT / "v016_actions.csv").open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "会话",
                "动作",
                "厂商回执",
                "离线规划秒",
                "执行秒",
                "录像秒",
                "FK目标误差X_mm",
                "Y_mm",
                "Z_mm",
                "最大帧间差ms",
                "补拍原因",
            ]
        )
        for ver, v in [("v015", prior), ("v016", r)]:
            for e in v["actions"]:
                w.writerow(
                    [
                        ver,
                        e["tag"],
                        e["outcome"],
                        round(e["planning_s"], 3),
                        e["sdk_s"],
                        round(e["video_s"], 2),
                        *(
                            [round(x, 3) for x in e["err"]]
                            if e["err"]
                            else ["", "", ""]
                        ),
                        round(e["skew_ms"], 2),
                        e["failed_postcheck"],
                    ]
                )


if __name__ == "__main__":
    summary()
