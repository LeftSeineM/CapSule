"""Recover measured endpoint tracks; interpolate missing intervals, never send commands."""

from build import *

m = mj.MjModel.from_xml_path(str(P / "scene.xml"))
F = 0.75280806


def pack(s):
    q = np.array(s["q"]).reshape(2, 6)
    jaw = np.array(s["grips"]) * 0.5 - 0.065
    return np.column_stack([q, jaw, -jaw]).ravel()


def tip(arr, i):
    return fk(i, arr[8 * i : 8 * i + 6])[0]


def smooth(u):
    u = np.clip(u, 0, 1)
    return u**3 * (10 + u * (-15 + 6 * u))


def object_pose(obj):
    axis = np.array(obj["axis"])
    if axis[0] < 0:
        axis = -axis
    return np.r_[obj["center"], F + obj["dims"][2] * 0.5, np.arctan2(axis[1], axis[0])]


def place(row, key, pose):
    offset = m.jnt_qposadr[m.joint(key + "_free").id]
    row[offset : offset + 7] = np.r_[
        pose[:3], np.cos(pose[3] / 2), 0.0, 0.0, np.sin(pose[3] / 2)
    ]


def get_events(ids, labels, origin):
    rows = []
    for ident, label in zip(ids.split(), labels.split(), strict=True):
        lines = (snap(ident) / "log.txt").read_text().splitlines()
        cmd = json.loads(lines[0])
        rep = json.loads(next(l[6:] for l in lines if l.startswith("REPLY ")))
        t0 = float(next(l for l in lines if l.startswith("BEGIN ")).split()[1])
        t1 = t0 + rep["elapsed_s"]
        rows.append(
            dict(
                id=ident,
                label=label,
                t0=t0 - origin,
                t1=t1 - origin,
                command=cmd,
                result=rep["outcome"],
                measure=state(ident),
                absolute=t0,
            )
        )
    return rows


def interpolated(r, time, initial):
    end = pack(r["measure"])
    u = np.clip((time - r["t0"]) / (r["t1"] - r["t0"]), 0.0, 1.0)
    c = r["command"]
    if c["kind"] == "grip":
        return initial + smooth(u / 0.85) * (end - initial)
    path = np.array(c["path"])
    indices = [0] if c["side"] == "left" else [1] if c["side"] == "right" else [0, 1]
    durations = np.maximum(
        0.16,
        1.875
        * np.max(abs(np.diff(path[:, indices], axis=0)), axis=(1, 2))
        / c["speed"],
    )
    lengths = np.maximum(3, np.ceil(durations / 0.035)) * 0.035
    at = np.r_[0, np.cumsum(lengths)]
    elapsed = min(time - r["t0"], at[-1])
    j = min(len(path) - 2, max(0, np.searchsorted(at, elapsed, side="right") - 1))
    v = smooth((elapsed - at[j]) / lengths[j])
    ans = initial + smooth(u) * (end - initial)
    for i in indices:
        sl = slice(8 * i, 8 * i + 6)
        ans[sl] = (
            path[j, i]
            + v * (path[j + 1, i] - path[j, i])
            + (1 - smooth(u)) * (initial[sl] - path[0, i])
            + smooth(u) * (end[sl] - path[-1, i])
        )
    return ans


def make(idx, ids, labels, initial, source, origin, endtime):
    rows = get_events(ids, labels, origin)
    times = np.unique(
        np.r_[np.arange(0, endtime, 1 / 30), endtime, [r["t1"] for r in rows]]
    )
    track = np.tile(m.qpos0, (len(times), 1))
    q = pack(state(initial))
    track[:, :16] = q
    for r in rows:
        moving = np.flatnonzero((times >= r["t0"]) & (times < r["t1"]))
        for j in moving:
            track[j, :16] = interpolated(r, times[j], q)
        q = pack(r["measure"])
        track[times >= r["t1"], :16] = q
    first = read(snap("c293f867") / "run19.json")["scene"]
    last = read(snap("05f77833") / "board_plan.json")["scene"]
    for i, key in enumerate(["left_base", "right_base"]):
        a = object_pose(first[key])
        b = object_pose(last[key])
        if idx != 1:
            for x in track:
                place(x, key, b)
            continue
        group = rows[i * 12 : (i + 1) * 12]
        t0 = group[4]["t0"]
        t1 = group[7]["t1"]
        start = tip(pack(group[3]["measure"]), i)
        dest = tip(pack(group[7]["measure"]), i)
        for j, t in enumerate(times):
            if t <= t0:
                continue
            if t >= t1:
                place(track[j], key, b)
                continue
            progress = smooth((t - group[5]["t0"]) / (group[5]["t1"] - group[5]["t0"]))
            tcp = tip(track[j], i)
            obj = a + (b - a) * progress
            obj[:3] += tcp - ((1 - progress) * start + progress * dest)
            obj[2] = max(obj[2], a[2])
            place(track[j], key, obj)
    # Cross-check joint ordering, TCP pose, and all recorded endpoints.
    data = mj.MjData(m)
    errors = []
    for r in rows:
        j = np.searchsorted(times, r["t1"])
        q = track[j]
        assert np.allclose(q[:16], pack(r["measure"]), atol=1e-9, rtol=0)
        data.qpos[:] = q
        mj.mj_forward(m, data)
        for i, side in enumerate(["left", "right"]):
            errors.append(
                np.linalg.norm(data.site(side + "_tcp").xpos - tip(q, i)) * 1000
            )
    assert max(errors) < 0.001
    np.savez_compressed(P / f"track{idx}.npz", times=times, qpos=track)
    report = dict(
        track=idx,
        video=source,
        duration=endtime,
        origin=origin,
        max_fk_roundtrip_mm=max(errors),
        events=rows,
    )
    (P / f"track{idx}.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=1), encoding="utf8"
    )
    print(idx, len(rows), len(times), max(errors), rows[-1]["t1"])


if __name__ == "__main__":
    for n, run in [(1, "外移"), (2, "分手对中")]:
        meta = read(D / f"65_1219{run}_来源.json")
        start = meta["head"]["start"]
        if n == 1:
            ids = "4def782b e418fe76 3ff94e71 5464f1ad 1fb97df7 bfd9bf72 3123a702 220b830f 8fda5ce8 d06b7283 95412892 28bdc57d 8442eb6a eecd636f a72e9a8f 1d2bdae1 9d28223d 2d6b55cb 85a185a1 395e7fc6 444ae3f3 ee268417 ac6f4a93 05f77833 172ddeb8 f3c5f7cf f85ac681 9dea5389 5c2a1562 d5b8ce03 1e2c50a1"
            labels = (
                "张爪 悬停 接近 闭爪 试抬 搬运 落座前 落座 卸力 松爪 撤手 返回 "
            ) * 2 + "双臂悬停 接近长板 对中一 对中二 调角 上撤 返回"
            initial = "c293f867"
        else:
            ids = "30a4284e 46be20d8 946691e9 891c27c8 1fa8b74a 95118d53 c02d6ce6 3433c33a"
            labels = "双臂悬停 接近长板 双腕对中 微调 右腕对中 右腕复调 上撤 返回"
            initial = "3c609e4d"
        make(
            n,
            ids,
            labels,
            initial,
            "65_1219" + run + "_全程.mp4",
            start,
            meta["head"]["end"] - start,
        )
    ids = "e730bc05 915da21e 24a2935b eaba0606 711c89cb e88798bb da084622 420b5939 60026856 03a91171 23d20ce3"
    labels = "双臂悬停 接近长板 双腕对中 右腕对中 右腕复调 同步下探 差量下探 开度复核 退回观察 上撤 返回"
    start = get_events(ids, labels, 0)[0]["absolute"] - 1
    end = get_events(ids, labels, start)[-1]["t1"] + 1
    make(3, ids, labels, "94c874eb", None, start, end)
