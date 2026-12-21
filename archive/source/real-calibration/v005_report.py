"""Summary and integrity checks over frozen captures. No motion."""

from v005_eval import *
import shutil
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm

plt.rcParams.update(
    {"font.family": "Microsoft YaHei", "font.size": 10, "axes.unicode_minus": False}
)


def report():
    r = load(ROOT / "v005_results.json")
    for k, h in load(ROOT / "v005_sources.json").items():
        assert digest(S / k) == h["sha256"]
    steps = [json.loads(v) for v in (L / "steps.jsonl").read_bytes().splitlines()]
    starts = [v["id"] for v in steps if v["event"] == "begin"]
    ends = [v["id"] for v in steps if v["event"] == "end"]
    assert (
        starts == ends and len(starts) == 2 and steps[-1]["event"] == "service_finish"
    )
    assert (
        r["video"]["complete"]
        and r["video"]["all_threads_stopped"]
        and not r["video"]["errors"]
    )
    assert r["reply"]["outcome"] == "settled" and r["home"]["outcome"] == "home"
    assert r["physical_release"] is False
    samples = r["table"]
    assert max(v["skew_ms"] for v in samples) <= 150
    end = [v for v in samples if v["tag"] == "home"]
    assert len(end) == 5 and all(
        max(abs(np.array(v["q"]))) < 0.06
        and max(abs(np.array(v["grips"]))) < 0.008
        and abs(v["lift_m"] - 0.5) < 0.004
        for v in end
    )

    def group(rows):
        results = {}
        for k in ["factory", "v003", "v004", "one_anchor", "two_anchors"]:
            x = np.array([v[k]["error"] for v in rows], float)
            results[k] = dict(
                count=len(x),
                missing=np.isnan(x).sum(),
                p50_p95_max=np.nanpercentile(x, [50, 95, 100]),
            )
        results["inverse_unavailable"] = {
            k: sum(v[k + "_theta"] is None for v in rows)
            for k in ("factory", "candidate")
        }
        return results

    out = {}
    for s in ["left", "right"]:
        rows = [v for v in r["rows"] if v["side"] == s and v["tag"] != "fixed"]
        out[s] = dict(pooled=group(rows), by_tag={})
        for tag in TAGS[1:]:
            subset = [v for v in rows if v["tag"] == tag]
            b = np.array([v["two_anchors"]["error"] for v in subset], float).reshape(
                -1, 3 if s == "left" else 2
            )
            out[s]["by_tag"][tag] = dict(
                group(subset),
                frames=len(b),
                passed_frames=(b <= 5).all(axis=1).sum(),
                per_feature_median=np.median(b, axis=0),
            )
    out["raw_table_frame_p95_range_mm"] = np.percentile(
        [v["p95_mm"] for v in samples], [0, 50, 100]
    )
    out["new_layout_only"] = True
    out["absolute_mm"] = None
    out["operational_release"] = False
    out["stages"] = {
        k: dict(
            planning_s=load(L / (k + "_plan.json"))["info"]["planning_s"],
            sdk_s=load(L / k / "report.json")["reply"]["elapsed_s"],
            start_in_video_s=load(L / k / "report.json")["request_time"]
            - max(v["first_wall_s"] for v in r["video"]["cameras"].values()),
        )
        for k in ["left01", "home"]
    }
    save(ROOT / "v005_summary.json", out)
    save(
        ROOT / "v005_candidate.json",
        dict(
            serial=r["serial"],
            model="post-hoc two post rotational alignment over v004; local diagnostic only",
            training="fixed:0..4",
            source_hash=digest(ROOT / "v005_results.json"),
            image_size=[640, 480],
            scene="same static white table, new layout only",
            fit=r["two_diagnostic_only"],
            lens_hash=digest(ROOT / "v004_candidate.json"),
            deploy=False,
            rollback="v001 nominal, no hardware changes",
        ),
    )
    fig, ax = plt.subplots(1, 2, figsize=(12.6, 4.7), dpi=130, facecolor="#f6f8fb")
    fig.subplots_adjust(left=0.075, right=0.972, bottom=0.23, top=0.73, wspace=0.25)
    fig.text(
        0.055,
        0.89,
        "65 号  /  换视角后，左腕的三个检查点有多准？",
        weight="bold",
        size=17,
        color="#123248",
    )
    fig.text(
        0.055,
        0.803,
        "两根柱子只用于初始校正。桌孔和木结留出检验。右臂在左腕换位期间保持不动。",
        color="#426078",
    )
    x = np.arange(4)
    tags = ["fresh", "left01", "still", "home"]
    for i, (title, col) in enumerate(
        [("桌孔", "#27837e"), ("木结 A", "#4577ac"), ("木结 B", "#be672d")]
    ):
        ax[0].plot(
            x,
            [out["left"]["by_tag"][k]["per_feature_median"][i] for k in tags],
            marker="o",
            label=title,
            color=col,
            lw=2,
        )
    ax[0].set_xticks(x, ["初始", "刚换位", "静止复拍", "复位后"])
    ax[0].set_ylim(0, 12.8)
    ax[0].axhline(5, ls="--", lw=1, color="#68798c")
    ax[0].set_ylabel("左腕各点误差中位数 / px")
    ax[0].legend(loc="upper center", ncol=3, frameon=False)
    for i, (name, col) in enumerate([("左腕", "#11766e"), ("右腕", "#547899")]):
        v = out[["left", "right"][i]]["pooled"]
        bars = ax[1].bar(
            np.arange(4) + 0.19 * (2 * i - 1),
            [
                v[k]["p50_p95_max"][1]
                for k in ["factory", "v004", "one_anchor", "two_anchors"]
            ],
            width=0.36,
            color=col,
            label=name,
        )
        ax[1].bar_label(bars, fmt="%.1f", size=9, padding=2)
    ax[1].set_xticks(np.arange(4), ["原厂", "v004", "单柱校正", "双柱校正"])
    ax[1].set_ylim(0, 84)
    ax[1].set_ylabel("各侧留出点合并 P95 / px")
    ax[1].legend(frameon=False)
    for a in ax:
        a.spines[:].set_visible(False)
        a.grid(axis="y", color="#e3ebf4")
        a.set_axisbelow(True)
        a.tick_params(length=0, pad=6)
    fig.text(
        0.055,
        0.063,
        "虚线为 5 px 检查线。右图排除拟合帧，包含 28 帧重复观测。两腕检查点不同，像素残差不能换算为指腹绝对高度。",
        size=9,
        color="#486078",
    )
    fig.savefig(ROOT / "v005_result.png")
    for k in ["fresh", "still", "home"]:
        shutil.copyfile(L / k / "preview.jpg", ROOT / ("v005_" + k + ".jpg"))
    print("verified", starts, out["stages"])


if __name__ == "__main__":
    report()
