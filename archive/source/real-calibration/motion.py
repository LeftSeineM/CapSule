"""Encoder response baseline, never estimates contact forces or object pose."""

from datasets import *
import xml.etree.ElementTree as ET
from collections import Counter

SN65 = "CONFIGURE_DEVICE_SERIAL"
SN85 = "CONFIGURE_DEVICE_SERIAL"


def names(side):
    return [side + "_arm_joint" + str(i) for i in range(1, 7)]


def from_urdf():
    tree = ET.parse(S85 / "live85.urdf")
    chain = {v.find("child").get("link"): v for v in tree.findall("joint")}
    out = []
    child = "left_arm_gripper_base_link"
    while child != "base_link":
        j = chain[child]
        origin = j.find("origin")
        tr = np.eye(4)
        if origin is not None:
            tr[:3, :3] = Rotation.from_euler(
                "xyz", np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
            ).as_matrix()
            tr[:3, 3] = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
        ax = j.find("axis")
        out.append(
            (
                j.get("name"),
                j.get("type"),
                tr,
                np.fromstring(ax.get("xyz"), sep=" ") if ax is not None else None,
            )
        )
        child = j.find("parent").get("link")
    return out[::-1]


CHAIN = from_urdf()


def fk85(q, lift):
    a = dict(zip(names("left"), q))
    a["lift_joint"] = lift
    t = np.eye(4)
    for name, kind, tr, ax in CHAIN:
        t = t @ tr
        if kind == "fixed":
            continue
        if kind == "prismatic":
            t[:3, 3] += t[:3, :3] @ ax * a[name]
        elif kind == "revolute":
            t[:3, :3] = t[:3, :3] @ Rotation.from_rotvec(ax * a[name]).as_matrix()
        else:
            raise ValueError(kind)
    return t[:3, 3] + t[:3, :3] @ [0.217, 0.0, -0.01], t[:3, :3]


def measurement(sn, group, rep, i, q0, goal, end, wall, source, outcome, lift=0.5):
    trans = lambda q: fk(i, np.asarray(q)) if sn == SN65 else fk85(q, lift)
    start, R0 = trans(q0)
    t, R1 = trans(goal)
    x, R2 = trans(end)
    requested = (t - start) * 1000
    delta = (x - start) * 1000
    d = np.linalg.norm(requested)
    u = requested / d if d > 1e-4 else None
    residual = delta - requested
    cross = delta - u * (delta @ u) if u is not None else None
    angle = np.degrees(Rotation.from_matrix(R2 @ R1.T).magnitude())
    bad = outcome in ("unsettled", "rejected", "error") or (
        d > 1.0 and delta @ u < 0.4 * d
    )
    return dict(
        robot_serial=sn,
        calibration_version="nominal-"
        + ("65-20261219" if sn == SN65 else "85-urdf-20261219"),
        session=group,
        step=rep,
        arm=["left", "right"][i],
        requested_delta_mm=requested,
        requested_basis="planned joint endpoints through recorded model",
        encoder_estimated_delta_mm=delta,
        vision_measured_delta_mm=None,
        independent_reference_delta_mm=None,
        residual_mm=residual,
        cross_axis_drift_mm=cross,
        orientation_error_deg=angle,
        measurement_uncertainty_mm=None,
        payload_kg=None,
        status=(
            "blocked" if outcome == "rejected" else ("uncertain" if bad else "partial")
        ),
        next_step="isolate_response" if bad else "independent_measurement",
        source=source,
        receipt=outcome,
        execution_seconds=wall,
        joint_error_rad=np.subtract(end, goal),
        start_q=q0,
        target_q=goal,
        end_q=end,
        requested_norm_mm=d,
        error_norm_mm=np.linalg.norm(residual),
        cross_norm_mm=np.linalg.norm(cross) if cross is not None else None,
        follow_ratio=delta @ u / d if u is not None else None,
        steady_time_s=None,
        interpolated_trajectory=None,
        model_training_allowed=False,
    )


def collect85():
    out = []
    issues = []
    for path in sorted(S85.glob("run85*events.jsonl")):
        events = list(map(json.loads, path.read_bytes().splitlines()))
        seq = 0
        for ix, x in enumerate(events):
            if x["event"] == "error":
                issues.append([path.name, ix, str(x)[:190]])
            if x["event"] != "begin":
                continue
            seq += 1
            y = next(
                r for r in events[ix + 1 :] if r["event"] in ("end", "error", "begin")
            )
            assert y["event"] == "end"
            j = y["state"]["joints"]
            actual = [j[n] for n in names("left")]
            start = next(
                r["state"]["joints"]
                for r in events[ix + 1 :]
                if r["event"] == "feedback"
            )
            assert (
                max(abs(np.subtract(x["start"], [start[n] for n in names("left")])))
                < 0.02
            )
            m = measurement(
                SN85,
                path.stem.split("-")[2],
                seq,
                0,
                x["start"],
                x["target"],
                actual,
                y["wall"] - x["wall"],
                path.name,
                "end",
                j["lift_joint"],
            )
            m["feedback_samples"] = [
                dict(
                    t_s=v["wall"] - x["wall"],
                    q=[v["state"]["joints"][n] for n in names("left")],
                )
                for v in events[ix + 1 :]
                if v["event"] == "feedback" and v["wall"] < y["wall"]
            ]
            out.append(m)
    return out, issues


def collect65():
    out = []
    for filename in [
        "65_标高_复算.zip",
        "65_1219Sol重抓_证据.zip",
        "65_1219交叉测高_证据.zip",
    ]:
        with zipfile.ZipFile(T / filename) as z:
            for path in z.namelist():
                if not path.endswith("plan.json"):
                    continue
                doc = json.loads(z.read(path))
                cmd = doc["request"]["command"] if "request" in doc else doc["command"]
                if cmd["kind"] != "segment":
                    continue
                key = path[: -len("plan.json")].rstrip("_")
                a = json.loads(z.read(key + "/report.json"))
                state = a["before"]["state"]
                actual = a["frames"][-1]["state"]
                reply = a["reply"]
                assert a["before"]["session"] == reply["session"]
                for i, side in enumerate(("left", "right")):
                    if cmd["side"] not in ("both", side):
                        continue
                    goal = cmd["path"][-1][i]
                    start = np.reshape(state["q"], (2, 6))[i]
                    end = np.reshape(actual["q"], (2, 6))[i]
                    m = measurement(
                        SN65,
                        reply["session"],
                        key,
                        i,
                        start,
                        goal,
                        end,
                        reply["elapsed_s"],
                        filename + "#" + path,
                        reply.get("outcome", "rejected"),
                    )
                    m.update(
                        command_id=reply["id"],
                        waypoints_rad=np.array(cmd["path"])[:, i],
                        speed_rad_s=cmd["speed"],
                        receipt_error=reply.get("error"),
                        start_time=a["request_time"],
                        after_stamp=a["frames"][-1]["frames"]["head"]["stamp_s"],
                    )
                    out.append(m)
    return sorted(out, key=lambda r: r["start_time"])


def earlier():
    out = []
    for label in ["单指令", "单指令续跑24", "架板25", "架板26"]:
        file = T / ("65_1216" + label + "_station.jsonl")
        ev = list(map(json.loads, file.read_bytes().splitlines()))
        assert ev[0]["serial"] == SN65
        for i, r in enumerate(ev):
            if r["event"] != "request" or r["command"]["kind"] != "segment":
                continue
            cmd = r["command"]
            reply = ev[i + 1]
            if reply["event"] != "receipt" or reply["seq"] != r["seq"]:
                raise ValueError("missing receipt")
            x = reply["reply"]
            readbacks = []
            for row in ev[i + 2 :]:
                if row["event"] != "frames":
                    break
                readbacks.append(row)
            if not readbacks:
                continue
            st = readbacks[-1]["state"]
            q = np.reshape(st["q"], (2, 6))
            for arm in (0, 1):
                if cmd["side"] not in ("both", ["left", "right"][arm]):
                    continue
                p = np.array(cmd["path"])[:, arm]
                m = measurement(
                    SN65,
                    ev[0]["session"],
                    cmd.get("stage", "step") + "-" + str(r["seq"]),
                    arm,
                    p[0],
                    p[-1],
                    q[arm],
                    x["elapsed_s"],
                    file.name,
                    x.get("outcome", "rejected"),
                )
                m.update(
                    command_id=x["id"],
                    waypoints_rad=p,
                    speed_rad_s=cmd["speed"],
                    start_time=r["wall"],
                    after_stamp=readbacks[-1]["wall"],
                )
                out.append(m)
    return out


def sample_metrics(arr):
    by_session = {
        k: [r["error_norm_mm"] for r in arr if r["session"] == k]
        for k in sorted(set(r["session"] for r in arr))
    }
    v = metrics([r["error_norm_mm"] for r in arr])
    if v:
        v.pop("median_bootstrap_95")
    ci = None
    if len(by_session) >= 5:
        samples = list(by_session.values())
        ci = np.percentile(
            [
                np.median(np.concatenate([samples[i] for i in ids]))
                for ids in np.random.default_rng(1219).integers(
                    0, len(samples), (2000, len(samples))
                )
            ],
            [2.5, 97.5],
        )
    return dict(
        rows=len(arr),
        session_count=len(by_session),
        endpoint_norm_mm=v,
        cluster_median_95_mm=ci,
        orientation_error_deg={
            k: v
            for k, v in (
                metrics([r["orientation_error_deg"] for r in arr]) or {}
            ).items()
            if "bootstrap" not in k
        },
        physical_accuracy_mm=None,
    )


def run():
    rows, issues = collect85()
    data = earlier() + collect65() + rows
    stats = {}
    for sn in [SN65, SN85]:
        for arm in ("left", "right"):
            a = [
                r
                for r in data
                if r["robot_serial"] == sn
                and r["arm"] == arm
                and r["requested_norm_mm"] > 0.01
            ]
            if not a:
                continue
            for label, sub in [
                ("all", a),
                ("1-20mm", [r for r in a if 1 <= r["requested_norm_mm"] <= 20]),
                ("gt20mm", [r for r in a if r["requested_norm_mm"] > 20]),
            ]:
                stats[sn[-2:] + arm + label] = sample_metrics(sub)
                if sub:
                    print(
                        sn[-2:],
                        arm,
                        label,
                        len(sub),
                        len(set(r["session"] for r in sub)),
                        round(
                            stats[sn[-2:] + arm + label]["endpoint_norm_mm"]["p95"], 2
                        ),
                    )
    x = next(x for x in data if x["session"] == "045357")
    original = load(S85 / "run85-20261219-045357-delta.json")
    assert np.allclose(x["requested_delta_mm"], original["planned"], atol=0.001)
    end = next(r["delta_mm"] for r in original["actual"] if r["name"] == "end")
    assert np.allclose(x["encoder_estimated_delta_mm"], end, atol=0.001)
    print(
        "85 historic",
        x["requested_delta_mm"],
        x["encoder_estimated_delta_mm"],
        original["actual"][-1]["delta_mm"],
    )
    problem = [x for x in data if x["receipt"] == "rejected"]
    for r in problem:
        print("fault", r["step"], r["target_q"], r["end_q"], r["joint_error_rad"])
    save(ROOT / "motion_records.json", data)
    save(
        ROOT / "motion_results.json",
        dict(
            summary=stats,
            post_session_errors=issues,
            reference85=original,
            receipt_counts=Counter(r["receipt"] for r in data),
        ),
    )


if __name__ == "__main__":
    run()
