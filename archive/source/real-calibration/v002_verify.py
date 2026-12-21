from v002_eval import *
from v002_plan import candidates
from collections import Counter
from figures import plt, title, finish, BLUE, RED, GREEN, GREY


def run():
    z = Series()
    a = load(ROOT / "v002_comparison.json")
    inference = load(ROOT / "v002_instances.json")
    owner = z.read("owner.json")
    assert owner["serial"] == SN and a["recording"]["complete"]
    assert z.read("home/report.json")["reply"]["outcome"] == "home"
    assert a["reset"]["max_joint_abs_rad"] < 0.06
    assert a["motion"]["receipt"] == "unsettled"
    assert all(not v.get("model_training_allowed", False) for v in [a["motion"]])
    with zipfile.ZipFile(ROOT / "v002_originals.zip") as original:
        for name, info in load(ROOT / "v002_sources.json").items():
            with original.open(name.replace(chr(92), "/")) as fp:
                assert hashlib.file_digest(fp, "sha256").hexdigest() == info["sha256"]
    with zipfile.ZipFile(ROOT / "v001_冻结.zip") as old:
        assert (
            digest(ROOT / "v001_冻结.zip")
            == "a0a61fb15b6585f17d14596bc61fd37e63da60cffd6baa8ccc9a56ab3c056d45"
        )
        m = json.loads(old.read("manifest.json"))
        for n, h in m["artifacts"].items():
            assert digest(ROOT / n) == h
    s = {}
    trials = {}
    for k in z.pack.namelist():
        if not k.endswith("passive.jsonl"):
            continue
        data = [
            r
            for r in map(json.loads, z.pack.read(k).splitlines())
            if r.get("event") == "sample"
        ]
        codes = [
            e
            for v in data
            if v["topic"] == "/application/error_codes"
            for e in v["message"]["error_codes"]
        ]
        quality = [v["message"] for v in data if v["topic"] == "/diagnostics"]
        valid = [
            u
            for v in quality
            for u in v["status"]
            if u["hardware_id"]
            in ("left_arm", "right_arm", "left_arm_gripper", "right_arm_gripper")
            and u["name"].endswith(": Motor Status")
        ]
        status = [
            v["message"]
            for v in data
            if v["topic"] == "/application/status_code"
            and (v["message"]["domain"], v["message"]["unit"]) in ((4, 177), (7, 2))
        ]
        s[k] = dict(
            robot_state=Counter(
                v["message"]["robot_state"]
                for v in data
                if v["topic"] == "/robot_state"
            ),
            errors=Counter(str((e["error_code"], e["level"])) for e in codes),
            statuses=Counter(
                str((c["domain"], c["unit"], c["state_code"], c["error_code"]))
                for c in status
            ),
            motor_messages=len(valid),
        )
        assert all(m["state_code"] == 2 and not m["error_code"] for m in status)
        assert set(s[k]["robot_state"]) == {0}
    for key in ["fixed", "right_view", "right_check", "before_home", "home"]:
        rows = z.measurements(key)
        assert all(
            np.ptp([x["stamp_s"] for x in row["frames"].values()]) <= 0.15
            for row, _ in rows
        )
        assert all(max(abs(np.array(row["state"]["grips"]))) < 0.008 for row, _ in rows)
        blind = [v for v in a["rows"] if v["phase"] == key]
        assert len(blind) == len(rows)
        trials[key] = dict(
            frames=len(rows),
            v1_fit=sum(v["v001_state"] == "fit" for v in blind),
            v2_fit=sum(v["v002_selected"] for v in blind),
        )
        for mark in ["knot", "hole"]:
            trials[key][mark] = {
                method: sum(
                    v["evaluations"][mark].get(method, {}).get("error_px", np.inf) <= 5
                    for v in blind
                )
                for method in ("factory", "reuse", "quick", "local")
            }
    p = z.read("right_view_plan.json")
    reranked = candidates(*z.measurements("fixed")[-1], "right")
    assert np.allclose(reranked[0]["path"], p["ranked"][0]["path"])
    assert np.allclose(p["request"]["command"]["path"], reranked[0]["path"])
    assert all(not x["conflicts"] for x in p["proofs"])
    print(trials)
    save(
        ROOT / "v002_audit.json",
        dict(
            status=s,
            views=trials,
            selected_score=p["ranked"][0]["utility"],
            candidate_count=len(reranked),
            serial=SN,
            device_release_checked=True,
            old_version_verified=True,
            raw_files_verified=True,
            physical_accuracy_verified=False,
        ),
    )
    fig, axs = plt.subplots(
        2, 2, figsize=(13.8, 9.1), gridspec_kw=dict(height_ratios=[1.16, 1])
    )
    fig.subplots_adjust(
        top=0.80, bottom=0.12, hspace=0.48, left=0.07, right=0.96, wspace=0.20
    )
    title(
        fig,
        "白桌实测  /  右腕转动后，哪些参照物真的可见？",
        "上排为 65 号右腕原图局部。蓝圈表示两根匹配木柱，橙色十字为原始投影，绿色加号使用上一会话的旋转修正，空心黄圈为检验点。",
    )
    for j, phase in enumerate(("fixed", "right_view")):
        x = axs[0, j]
        image = rgb(z.measurements(phase)[0][1]["right"])
        x.imshow(image[:, :, ::-1])
        r = next(v for v in inference["rows"] if v["phase"] == phase)
        for obj in r["fit"]["instances"]:
            x.scatter(*obj["centroid"], s=570, ec=BLUE, facecolors="none", lw=1.8)
        for n in ("knot", "hole"):
            if r[n]["observed"] is not None:
                x.scatter(
                    *r[n]["observed"], s=135, ec="#ffd640", facecolors="none", lw=2
                )
                x.scatter(*r[n]["factory"], marker="x", s=90, color="#ff6633", lw=2)
                x.scatter(*r[n]["reuse"], marker="+", s=110, color="#00f5b9", lw=2)
        x.set_xlim(0, 539)
        x.set_ylim(469, 216)
        x.axis("off")
        x.set_title(["固定视角 · 桌孔被遮挡", "主动视角 · 桌孔露出，仍有较大残差"][j])
    labels = ["名义模型", "跨会话复用", "本场首帧", "逐帧局部"]
    keys = ["factory", "reuse", "quick", "local"]
    for j, (phase, mark) in enumerate([("fixed", "knot"), ("right_view", "knot")]):
        x = axs[1, j]
        vals = [a["summary"][phase][mark][k]["error_px"]["median"] for k in keys]
        idx = np.arange(4)
        if j:
            bar = x.bar(idx - 0.18, vals, 0.36, color=GREEN, label="木结")
            hole = [a["summary"][phase]["hole"][k]["error_px"]["median"] for k in keys]
            bh = x.bar(idx + 0.18, hole, 0.36, color=BLUE, label="桌孔")
            x.bar_label(bh, fmt="%.1f", padding=2)
            x.legend(frameon=False, ncol=2)
        else:
            bar = x.bar(idx, vals, 0.58, color=GREEN)
        x.set_xticks(idx, labels)
        x.bar_label(bar, fmt="%.1f", padding=2)
        x.set_ylim(0, 78 if not j else 39)
        x.set_ylabel("留出点像素距离中位数")
        x.set_title(["固定视角 · 木结", "主动视角 · 木结与桌孔"][j])
    finish(
        fig,
        "v002_compare.png",
        "每个视角 5 帧，来自同一次空载实验。局部拟合与复用均为采后对照。右腕回执超出到位阈值，该段已隔离。",
    )


if __name__ == "__main__":
    run()
