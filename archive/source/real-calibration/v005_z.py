"""Offline height replay and first-contact metrology check. No command path."""

from v005_eval import *
from v004_local import compare_first_contact, blocked_contact, table_at
from v004_height import depth_geometry, fit
from v003_audit import video
from time import perf_counter
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

Z = S / "v005_zcheck"
spots = np.array(
    [[665, 150], [665, 0], [665, -150], [775, 145], [775, 0], [775, -145]], float
)


def first_contact(event):
    # No inferred contact from uncalibrated forces. Accept only independent event records.
    if (
        not event
        or event.get("kind") != "first_contact"
        or event.get("reference") != "independent"
        or not event.get("event_id")
    ):
        return {"status": "missing first-contact reference", "observed_z_mm": None}
    return compare_first_contact(**event["metrology"])


def synthetic():
    # Unit test only. Arbitrary synthetic inputs do not specify physical control parameters.
    test = dict(
        kind="first_contact",
        reference="independent",
        event_id="unit-test",
        metrology=dict(
            observed_pad_z_mm=101,
            reference_z_mm=100,
            metrology_bound_mm=0.5,
            compression_bound_mm=0.2,
            time_bound_s=0.05,
            normal_speed_bound_mm_s=2,
        ),
    )
    ans = first_contact(test)
    assert (
        np.allclose(ans["interval_mm"], [0.2, 1.8])
        and not ans["global_update"]
        and not ans["motion"]
    )
    for v in [
        None,
        dict(test, kind="stopped"),
        dict(test, reference="FK"),
        dict(test, event_id=None),
    ]:
        assert first_contact(v)["observed_z_mm"] is None
    try:
        first_contact(
            dict(test, metrology=dict(test["metrology"], time_bound_s=float("nan")))
        )
    except ValueError:
        pass
    else:
        raise AssertionError("nan bound")
    return dict(synthetic_only=True, passed=6, comparison=ans)


def audit():
    t = perf_counter()
    r = load(Z / "records.json")["records"]
    sn = r[0]["serial"]
    assert (
        sn == "CONFIGURE_DEVICE_SERIAL"
        and sn == r[-1]["serial"]
        and r[-1]["stopped"]
        and not r[-1]["errors"]
    )
    assert all(digest(Z / n) == h for n, h in r[-1]["sha256"].items())
    assert r[1]["recording"]["healthy"] and r[-2]["recording"]["healthy"]
    obs = [a for a in r if "depth" in a.get("frames", {})]
    assert len(obs) == 6
    states = [a[k] for a in obs for k in ("state_before", "state")]
    assert np.max(np.ptp([a["q"] for a in states], axis=0)) < 0.005 and all(
        max(abs(np.array(a["grips"]))) < 0.008 for a in states
    )
    ref = profile()
    p = ref["slopes_mm_per_100_and_intercept"]
    rows = []
    sc = initial_scene(*burst(L / "fixed")[1])
    for a in obs:
        skew = np.ptp([k["stamp_s"] for k in a["frames"].values()])
        assert skew <= 0.15 and a["session"] == r[0]["session"] and not a["errors"]
        assert all(digest(Z / v["file"]) == v["sha256"] for v in a["frames"].values())
        d = decode_depth((Z / a["frames"]["depth"]["file"]).read_bytes())
        status = table_at(sn, a["state"], d, [665, 0])
        g = depth_geometry(d)
        pts = (g.origin + g.rays * d[:, :, None]).reshape(-1, 3)
        tiles, ids, _ = extract(d, sc)
        # Keep training cells spatially disjoint from the six test discs.
        dist = np.linalg.norm(tiles[:, None, :2] - spots[None, :, :], axis=2)
        clean = tiles[dist.min(axis=1) > 80]
        h = fit(clean)
        values = []
        for xy in spots:
            q = pts[np.sum((pts[:, :2] - xy) ** 2, axis=1) < 900]
            assert len(q) >= 120 and np.ptp(np.percentile(q[:, 2], [5, 95])) < 12
            values.append(
                dict(
                    n=len(q),
                    height_mm=np.median(q[:, 2]),
                    z_p05_p95=np.percentile(q[:, 2], [5, 95]),
                    local_mm=(design(xy[None]) @ h)[0],
                    frozen_mm=(design(xy[None]) @ p)[0],
                )
            )
        rows.append(
            dict(
                skew_ms=skew * 1000,
                frame=a["frames"]["depth"]["file"],
                points=values,
                table=status,
                training_tiles=len(clean),
            )
        )
    forces = {}
    for k, v in r[7]["static_wrench"].items():
        z = np.array([x[5] for x in v["values"]])
        ts = np.array([x[1] for x in v["values"]])
        assert np.isfinite(z).all() and len(z) > 500
        forces[k] = dict(
            n=len(z),
            median_raw=np.median(z),
            sigma_raw=np.std(z),
            max_interval_ms=1000 * np.max(np.diff(ts)),
            frequency_hz=(len(z) - 1) / np.ptp(ts),
            units=None,
        )
    val = lambda key: np.array([[e[key] for e in x["points"]] for x in rows])
    heights = val("height_mm")
    summary = dict(
        xy_mm=spots,
        median_z_mm=np.median(heights, axis=0),
        repeat_range_mm=np.ptp(heights, axis=0),
        frozen_mm=val("frozen_mm")[0],
        frozen_p95_mm=np.percentile(abs(heights - val("frozen_mm")), 95),
        local_p95_mm=np.percentile(abs(heights - val("local_mm")), 95),
    )
    data = dict(
        serial=sn,
        session=r[0]["session"],
        initial=states[0],
        final=states[-1],
        summary=summary,
        rows=rows,
        empty_wrench=forces,
        tactile=r[7]["tactile"],
        publishers=load(Z / "publishers.json"),
        capability=load(Z / "sdk_api.json"),
        step4=blocked_contact(),
        real_contact=first_contact(None),
        test=synthetic(),
        motion=False,
        physical_measurement_of_pad_mm=None,
        elapsed_analysis_s=perf_counter() - t,
    )
    save(ROOT / "v005_z.json", data)
    print(summary, forces)
    plt.rcParams.update(
        {"font.family": "Microsoft YaHei", "font.size": 10, "axes.unicode_minus": False}
    )
    fig, ax = plt.subplots(1, 2, figsize=(11.6, 4.6), dpi=125, facecolor="#f5f8fb")
    fig.subplots_adjust(left=0.08, right=0.966, bottom=0.24, top=0.73, wspace=0.26)
    fig.text(
        0.052,
        0.882,
        "65 号  /  白桌六点高度复核",
        size=17,
        weight="bold",
        color="#183449",
    )
    fig.text(
        0.052,
        0.786,
        "实机静止采集  ·  6 帧深度  ·  每个区域半径 30 mm  ·  未触桌",
        color="#426078",
    )
    a, b = ax
    x = np.arange(6)
    a.plot(x, summary["frozen_mm"], "s--", color="#ac592c", label="冻结平面")
    a.errorbar(
        x,
        np.median(heights, 0),
        yerr=[
            np.median(heights, 0) - heights.min(0),
            heights.max(0) - np.median(heights, 0),
        ],
        fmt="o",
        capsize=5,
        color="#087f80",
        label="实测深度及帧间范围",
    )
    a.set_xticks(x, ["近左", "近中", "近右", "远左", "远中", "远右"])
    a.set_ylabel("机器人坐标系下桌面估计 / mm")
    a.set_ylim(748.3, 754.2)
    a.legend(ncol=2, loc="lower center", frameon=False)
    for k, s, c in [
        ("left_world", "左臂", "#087f80"),
        ("right_world", "右臂", "#4577ac"),
    ]:
        q = r[7]["static_wrench"][k]["values"]
        b.plot(
            [v[1] - q[0][1] for v in q],
            [v[5] - forces[k]["median_raw"] for v in q],
            color=c,
            lw=0.65,
            label=s,
        )
    b.set_ylabel("空载 Z 读数减去各自中位数 / 原始值")
    b.set_xlabel("时间 / 秒")
    b.legend(ncol=2, loc="upper right", frameon=False)
    b.set_ylim(-0.35, 0.38)
    for a in ax:
        a.spines[:].set_visible(False)
        a.grid(axis="y", color="#e1e9f0")
        a.set_axisbelow(True)
    fig.text(
        0.047,
        0.045,
        "左右按机器人坐标系。左图为同一深度链的一致性检查，右图为静止波动。两者均未验证首次接触位置和停止距离。",
        color="#426078",
        size=9,
    )
    fig.savefig(ROOT / "v005_z.png")
    target = ROOT / "v005_z_originals.zip"
    if not target.exists():
        with zipfile.ZipFile(target, "x", compression=zipfile.ZIP_STORED) as z:
            for n in Z.glob("*"):
                if n.is_file():
                    z.write(n, "v005_zcheck/" + n.name)
    with zipfile.ZipFile(target) as z:
        assert z.testzip() is None
        for n in Z.glob("*"):
            if n.is_file():
                assert (
                    digest(n)
                    == hashlib.sha256(z.read("v005_zcheck/" + n.name)).hexdigest()
                )
        video(z, "v005_zcheck")


if __name__ == "__main__":
    audit()
