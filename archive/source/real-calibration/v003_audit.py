"""Frozen-test and sensor audit; open archives only. No motion or sensor writes."""

from datasets import *
from v002_eval import Series
from collections import Counter
from white_check import plane
from markerless import initial_scene
from v003_freeze import estimate
from replay_localization65 import positions
from maintenance import SN65
import subprocess

LOCK = "6ecb88f6e9b147baec3c4eb74eaf7c6fb7b8b23057d8da317a2150c04faf18fb"


def fault():
    z = Series()
    cmd = z.read("right_view_plan.json")["request"]["command"]
    before, target = np.array(cmd["path"])[:, 1]
    after = np.array(z.measurements("right_check")[-1][0]["state"]["q"][6:])
    xyz = lambda q: fk(1, q)[0] * 1000
    contribution = []
    for k in range(6):
        test = after.copy()
        test[k] = target[k]
        contribution.append(xyz(after) - xyz(test))
    return dict(
        requested_mm=xyz(target) - xyz(before),
        estimated_mm=xyz(after) - xyz(before),
        joint_residual_rad=after - target,
        individual_substitution_effect_mm=contribution,
        receipt=z.read("right_view/report.json")["reply"],
        no_replay=True,
    )


def profile():
    model = ROOT / "v003_candidate.json"
    if digest(model) != LOCK:
        raise ValueError("v003 hash mismatch")
    a = load(model)
    if a["serial"] != SN65 or a["calibration_sha256"] != digest(T / "calibration.json"):
        raise ValueError("identity mismatch")
    return a


def audit_frames(z, name, pack):
    rec = json.loads(z.read(name + "/records.json"))["records"]
    first = rec[0]
    closing = rec[-1]
    diagnostics = rec[1]["recording"]["diagnostics"]
    assert (
        first["serial"] == closing["serial"] == SN65
        and first["session"] != pack["training"]["session"]
    )
    assert closing["stopped"] and not closing["errors"]
    for fn, h in closing["sha256"].items():
        assert hashlib.sha256(z.read(name + "/" + fn)).hexdigest() == h
    rows = []
    obs = [v for v in rec if "state" in v]
    for seq, r in enumerate(obs):
        f = {k: z.read(name + "/" + v["file"]) for k, v in r["frames"].items()}
        assert all(
            hashlib.sha256(f[k]).hexdigest() == v["sha256"]
            for k, v in r["frames"].items()
        )
        levels = {
            k: float(np.median(cv2.imdecode(np.frombuffer(f[k], np.uint8), 0)))
            for k in ("head", "left", "right")
        }
        objects = initial_scene(r, f)
        skew = np.ptp([x["stamp_s"] for x in r["frames"].values()])
        state = np.max(abs(np.subtract(r["state"]["q"], r["state_before"]["q"])))
        row = dict(
            index=seq,
            brightness=levels,
            detections=Counter(x["kind"] for x in objects.values()),
            skew_s=skew,
            qspan_rad=state,
            table=plane(decode_depth(f["depth"])),
        )
        failures = []
        if min(levels.values()) < 60:
            failures.append("dark")
        if skew > 0.15:
            failures.append("skew")
        if state >= 0.005:
            failures.append("moving")
        if row["detections"]["post"] != 4 or row["detections"]["cap"] != 1:
            failures.append("incomplete_map")
        if not failures:
            raise RuntimeError("new valid data requires full held-out readout")
        row.update(reasons=failures, decision="missing", error_px=None, error_mm=None)
        rows.append(row)
    state = obs[-1]["state"]
    return dict(
        identity=first,
        recording=closing,
        rows=rows,
        motor_result={
            k: diagnostics.get(k)
            for k in [
                "left_error",
                "right_error",
                "joint_fields",
                "sdk_version",
                "dynamic",
            ]
        },
        max_abs_q_rad=max(abs(np.array(state["q"]))),
        grips=state["grips"],
        lift_m=state["lift_m"],
        submitted_motion=False,
    )


def wrench(z):
    rec = json.loads(z.read("v003_static/records.json"))["records"]
    x = next(r for r in rec if "static_wrench" in r)
    out = {}
    for k, v in x["static_wrench"].items():
        a = v["values"]
        t = np.array([r[1] for r in a])
        y = np.array([r[3:] for r in a])
        ordered = np.diff(t)
        out[k] = dict(
            n=len(a),
            frames=list(set(r[2] for r in a)),
            elapsed_s=t[-1] - t[0],
            effective_hz=(len(t) - 1) / (t[-1] - t[0]),
            median_dt_ms=np.median(ordered) * 1000,
            max_dt_ms=max(ordered) * 1000,
            nonincreasing=int(np.sum(ordered <= 0)),
            median=np.median(y, axis=0),
            std=y.std(0),
            p05_p95=np.percentile(y, [5, 95], axis=0),
            short_window_change=np.median(y[-60:], axis=0) - np.median(y[:60], axis=0),
            unit=None,
        )
    effort = rec[1]["recording"]["diagnostics"]
    vals = effort["samples"]
    e = np.array([r[1] for r in vals])
    return dict(
        streams=out,
        effort_names=effort["effort_names"],
        effort_std=e.std(0),
        effort_poll_hz=(len(vals) - 1) / (vals[-1][0] - vals[0][0]),
        effort_unit=None,
        force_hardware=None,
        zero_force_calibrated=False,
        normal_contact_supported=None,
        local_stop_latency=None,
        contact_permitted=False,
    )


def video(z, k):
    tr = []
    for side in ("head", "left", "right"):
        raw = z.read(k + "/" + side + ".mjpg")
        idx = list(map(json.loads, z.read(k + "/" + side + ".jsonl").splitlines()))
        tr.append((raw, idx, np.array([x[1] for x in idx])))
    t0 = max(d[2][0] for d in tr)
    t1 = min(d[2][-1] for d in tr)
    target = ROOT / (k + ".mp4")
    if target.exists():
        return
    with subprocess.Popen(
        [
            "ffmpeg",
            "-loglevel",
            "error",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "bgr24",
            "-s",
            "960x900",
            "-r",
            "15",
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-crf",
            "19",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(target),
        ],
        stdin=subprocess.PIPE,
    ) as pr:
        for t in np.arange(t0, t1, 1 / 15):
            views = []
            for i, (raw, index, stamps) in enumerate(tr):
                row = index[np.argmin(abs(stamps - t))]
                off, n = row[-2:]
                views.append(
                    cv2.resize(
                        rgb(raw[off : off + n]), (960, 540) if i == 0 else (480, 360)
                    )
                )
            pr.stdin.write(np.vstack([views[0], np.hstack(views[1:])]).tobytes())
        pr.stdin.close()
        if pr.wait():
            raise RuntimeError("movie")


def run():
    p = profile()
    out = dict(candidate_hash=LOCK, version=p["version"], v002_failure=fault())
    with zipfile.ZipFile(ROOT / "v003_originals.zip") as z:
        for n in ("v003_pre", "v003_static"):
            out[n] = audit_frames(z, n, p)
            video(z, n)
            print(
                n,
                [v["brightness"] for v in out[n]["rows"][:1]],
                out[n]["max_abs_q_rad"],
                out[n]["recording"]["frames"],
            )
        out["force"] = wrench(z)
        print(
            [
                (k, a["effective_hz"], a["max_dt_ms"], a["median"][2], a["std"][2])
                for k, a in out["force"]["streams"].items()
            ]
        )
        events = [
            v
            for v in map(json.loads, z.read("v003_pre/passive.jsonl").splitlines())
            if v.get("event") == "sample"
        ]
        out["health"] = dict(
            state=Counter(
                x["message"]["robot_state"]
                for x in events
                if x["topic"] == "/robot_state"
            ),
            warnings=Counter(
                str((y["error_code"], y["level"]))
                for x in events
                if x["topic"] == "/application/error_codes"
                for y in x["message"]["error_codes"]
            ),
        )
        print(out["health"])
        (ROOT / "v003_final.jpg").write_bytes(z.read("v003_static/preview.jpg"))
    out["test"] = dict(
        phase="v003_static",
        frames=[r["index"] for r in out["v003_static"]["rows"][:5]],
        independent_poses=1,
        per_arm_attempts=5,
        accepted=0,
        heldout_pose_groups=0,
        verdict="reject_for_deployment",
        return_to="v001 nominal metadata and v002 read-only diagnostics",
        absolute_mm=None,
        nominal_vs_reuse_p95_px=None,
    )
    save(ROOT / "v003_result.json", out)


if __name__ == "__main__":
    run()
