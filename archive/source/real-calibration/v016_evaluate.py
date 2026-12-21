"""Post-run offline scoring. No command transport. Run from workspace root."""

from v015_surface import *
from scipy.spatial import cKDTree
from v012_planes import points
from collections import Counter
from time import time
import csv


# Verification thresholds registered before collection.
def score(tag, k, seq):
    data = [evaluate(a, f, k) for a, f in seq]
    scores = {}
    for part in ["body", "fingers"]:
        valid = []
        for sample in data:
            b = sample["surface"][part]
            if (
                b["n"] < 100
                or b.get("mad", np.inf) > 15
                or b.get("pct_over60", 1) > 0.25
            ):
                continue
            d = b["delta_p10_med_p90"][1]
            valid.append([d, d - sample["board"], d - sample["shift"]])
        scores[part] = dict(
            valid=len(valid),
            n=len(data),
            signed_median_mm=np.median(valid, 0) if len(valid) >= 3 else None,
        )
    return dict(tag=tag, side=k, measurements=data, scores=scores)


def evidence(folder, tag):
    seq = burst(folder / tag)
    assert all(
        x["session"]
        == load(folder.parent / (folder.name[:4] + "_owner.json"))["session"]
        for x, _ in seq
    )
    return seq


def audit(folder, session):
    L = folder
    actions = []
    failed = []
    checks = []
    for p in sorted(L.glob("*_proof.json"), key=lambda x: x.stat().st_mtime):
        tag = p.stem[:-6]
        f = L / tag / "report.json"
        if not f.exists():
            continue
        plan = load(p)
        r = load(f)
        if not r.get("reply"):
            failed.append([tag, r.get("blocked")])
            continue
        assert r["reply"]["session"] == session
        if tag in ("L1", "L2", "reset3", "finalhome"):
            src = {
                "L1": "L1check",
                "L2": "L2check",
                "reset3": "pLC1",
                "finalhome": "finalverify",
            }[tag]
        else:
            src = tag
        seq = evidence(L, src)
        assert seq[0][0]["frames"]["head"]["stamp_s"] >= r["request_time"]
        k = int(plan["side"] == "right")
        q = np.array([v["state"]["q"] for v, f in seq]).reshape(-1, 2, 6)
        qmean = q.mean(0)
        actual = fk(k, qmean[k])[0] * 1000
        if plan["kind"] == "home":
            err = None
        else:
            err = actual - plan.get("test_xyz_mm", plan["goal_mm"])
        target = np.array(plan["request"]["expected"]["q"]).reshape(2, 6)
        movement = actual - fk(k, target[k])[0] * 1000
        actions.append(
            dict(
                tag=tag,
                source=src,
                side=k,
                id=r["reply"]["id"],
                type=plan["kind"],
                start=target[k],
                end=qmean[k],
                sdk_s=r["reply"]["elapsed_s"],
                planning_s=plan["planning_s"],
                sent_time=r["request_time"],
                goal=plan.get("test_xyz_mm", plan["goal_mm"]),
                delta=movement,
                feedback_xyz=actual,
                err=err,
                outcome=r["reply"]["outcome"],
                skew_ms=max(
                    1000 * np.ptp([a["stamp_s"] for a in x["frames"].values()])
                    for x, f in seq
                ),
                failed_postcheck=r.get("blocked"),
                peak_follow_rad=r["reply"].get("max_follow_error_rad"),
                residual_rad=r["reply"].get("residual_rad"),
                measured_frames=len(seq),
                min_floor_mm=min(v["min_floor_mm"] for v in plan["proofs"]),
            )
        )
    for f in L.glob("*/report.json"):
        v = load(f)
        if v.get("blocked") or v.get("discarded_timing"):
            checks.append(
                [f.parent.name, v.get("blocked"), len(v.get("discarded_timing", []))]
            )
    cam = load(L / "finish/report.json")["sealed"]["recording"]
    assert cam["complete"] and not cam["errors"] and cam["all_threads_stopped"]
    start = max(x["first_wall_s"] for x in cam["cameras"].values())
    for a in actions:
        a["video_s"] = a["sent_time"] - start
    journal = list(map(json.loads, (L / "steps.jsonl").read_bytes().splitlines()))
    begin = [v["id"] for v in journal if v["event"] == "begin"]
    ends = [v["id"] for v in journal if v["event"] == "end"]
    assert begin == ends == [v["id"] for v in actions]
    return dict(
        actions=actions,
        not_submitted=failed,
        checks=checks,
        cameras=cam,
        duration_s=min(x["last_wall_s"] for x in cam["cameras"].values()) - start,
        counts=dict(Counter(a["outcome"] for a in actions)),
        plan_s=sum(a["planning_s"] for a in actions),
        sdk_s=sum(a["sdk_s"] for a in actions),
    )


def visual(seq, k):
    # Frame-median native depth, color mapping uses only the optical chain. No arm FK.
    from table65 import optics

    j = seq[-1][0]["state"]["positions"]
    d = np.array([decode_depth(f["depth"]) for a, f in seq])
    grid = np.sort(d, axis=0)[len(d) // 2]
    pts = points(grid, j)
    roi = pts[
        (pts[:, 0] > 350)
        & (pts[:, 0] < 625)
        & (pts[:, 2] > 935)
        & (pts[:, 2] < 1170)
        & (pts[:, 1] * (1 - 2 * k) > 120)
        & (pts[:, 1] * (1 - 2 * k) < 390)
    ]
    o, R = optics(j, True)
    uv = cv2.projectPoints((roi - o) @ R, np.zeros(3), np.zeros(3), K0, D0)[0].reshape(
        -1, 2
    )
    gray = np.median(
        [cv2.cvtColor(rgb(f["head"]), cv2.COLOR_BGR2GRAY) for a, f in seq], 0
    ).astype("uint8")
    return gray, cKDTree(uv), roi


def matched(L, a, b, k):
    # Mutual, forward/backward tracked features on moving hardware, reject depth edges.
    h0, t0, c0 = visual(evidence(L, a), k)
    h1, t1, c1 = visual(evidence(L, b), k)
    mask = np.zeros_like(h0)
    mask[300:630, 10:285] = 255
    if k:
        mask = mask[:, ::-1].copy()
    pts = cv2.goodFeaturesToTrack(h0, 240, 0.003, 5, mask=mask, blockSize=5)
    f, st, _ = cv2.calcOpticalFlowPyrLK(h0, h1, pts, None, winSize=(19, 19), maxLevel=3)
    rev, sr, _ = cv2.calcOpticalFlowPyrLK(h1, h0, f, None, winSize=(19, 19), maxLevel=3)
    good = (
        (st.ravel() > 0)
        & (sr.ravel() > 0)
        & (np.linalg.norm((rev - pts).reshape(-1, 2), axis=1) < 0.6)
    )
    mv = []
    for u, v in zip(pts[good, 0], f[good, 0]):
        ends = []
        for px, tree, cloud in [(u, t0, c0), (v, t1, c1)]:
            d, idx = tree.query(px, k=9)
            if d[-1] > 6 or d[0] > 2.7:
                break
            near = cloud[idx]
            if np.ptp(near[:, 2]) > 12:
                break
            ends.append(np.median(near, axis=0))
        if len(ends) == 2:
            mv.append(dict(uv0=u, uv1=v, delta=ends[1] - ends[0]))
    return dict(
        tracked=int(good.sum()),
        accepted=len(mv),
        raw=mv,
        delta_xyz=np.median([v["delta"] for v in mv], 0) if len(mv) >= 4 else None,
        spread_z=(
            np.percentile([v["delta"][2] for v in mv], [10, 90])
            if len(mv) >= 4
            else None
        ),
    )


def summary(pairs):
    data = {}
    for key in ["base", "changed"]:
        e = np.array([v[key]["err"] for v in pairs])
        data[key] = dict(
            mean_abs_xyz=np.mean(abs(e), axis=0),
            euclidean=np.linalg.norm(e, axis=1),
            mean_3d=np.mean(np.linalg.norm(e, axis=1)),
            max_3d=np.max(np.linalg.norm(e, axis=1)),
            z_abs_mean=np.mean(abs(e[:, 2])),
            z_max=np.max(abs(e[:, 2])),
        )
    return data


def run():
    assert (
        digest(ROOT / "v015_frozen.json")
        == "f65f074dcae02a665dc9bc1e19e61ac7ac89de93c51c4804874b6734cc956785"
    )
    assert (
        digest(ROOT / "v016_follow.json")
        == "5d796735a4fbb27ded91a2d172242f8b21917af6d21801e24971970ef190b4ab"
    )
    fixed = load(ROOT / "v015_frozen.json")
    for file, h in fixed["hashes"].items():
        p = {
            "calibration.json": T / "calibration.json",
            "geometry.zip": W
            / "xr-nut-assembly-fork/nutbot/kinematics/data/geometry.zip",
        }.get(file, ROOT / file)
        assert digest(p) == h
    for ver in ["v015", "v016"]:
        L = S / (ver + "_live")
        r = audit(L, load(S / (ver + "_owner.json"))["session"])
        acts = {v["tag"]: v for v in r["actions"]}
        pairs = []
        for test in ["C"] if ver == "v015" else ["D", "E"]:
            for k, side in enumerate("LR"):
                a = side + test + "0"
                b = side + test + "1"
                assert np.allclose(acts[a]["goal"], acts[b]["goal"])
                m = matched(L, a, b, k)
                pairs.append(
                    dict(
                        pair=side + test,
                        base=acts[a],
                        changed=acts[b],
                        start_diff_rad=max(abs(acts[a]["start"] - acts[b]["start"])),
                        independent=m,
                    )
                )
                print(a, b, "matched", m["accepted"], m["delta_xyz"], m["spread_z"])
        r["pairs"] = pairs
        r["summary"] = summary(pairs)
        print(ver, r["counts"], r["duration_s"], r["plan_s"], r["sdk_s"], r["summary"])
        compare = []
        tests = (
            [
                "L0",
                "R0",
                "L1check",
                "L2check",
                "L3",
                "LA",
                "RA",
                "LB",
                "RB",
                "LBdirect",
                "RBdirect",
                "LC0",
                "RC0",
                "LC1",
                "RC1",
            ]
            if ver == "v015"
            else ["LD0", "LD1", "RD0", "RD1", "LE1", "LE0", "RE1", "RE0"]
        )
        for tag in tests:
            compare.append(score(tag, int(tag.startswith("R")), evidence(L, tag)))
        r["compare"] = compare
        for part in ["body", "fingers"]:

            def pool(tags):
                a = np.array(
                    [
                        v["scores"][part]["signed_median_mm"]
                        for v in compare
                        if v["tag"] in tags
                        and v["scores"][part]["signed_median_mm"] is not None
                    ]
                )
                if not len(a):
                    return dict(n=0)
                return dict(
                    n=len(a),
                    median=np.median(abs(a), axis=0),
                    mean=np.mean(abs(a), axis=0),
                    max=np.max(abs(a), axis=0),
                )

            r[part] = dict(
                all=pool(tests),
                left=pool([k for k in tests if k[0] == "L"]),
                right=pool([k for k in tests if k[0] == "R"]),
            )
            print(part, r[part]["all"])
        save(ROOT / (ver + "_measured.json"), r)


if __name__ == "__main__":
    run()
