"""Read-only. Static baseline and retrospective normal completion. No touch or device commands."""

from datasets import *
from v004_local import profile
from v005_wrench import change
from v003_audit import video
import pickle

S = W / ".tmp/height65_dec19"
Z = S / "v006_zero"
L = S / "v005_live"


class JPEG(pickle.Unpickler):
    def find_class(self, *args):
        raise ValueError("unexpected object in image archive")


def drift():
    # Time origin is the receipt for a NORMAL trajectory, not a stop request.
    report = load(L / "left01/report.json")
    origin = report["reply_time"]
    d = L / "originals/sdk_camera_originals"
    base = d / "head_rgb_stream.pkl"
    assert (
        digest(base)
        == load(ROOT / "v005_sources.json")[str(base.relative_to(S))]["sha256"]
    )
    out = []
    prev = None
    with base.open("rb") as f:
        for ln in (d / "head_rgb_stream_timestamps.jsonl").read_bytes().splitlines():
            meta = json.loads(ln)
            t, buf = JPEG(f).load()
            assert abs(t - meta["wall"]) < 0.001
            if t - origin < -1.9:
                continue
            if t - origin > 1.8:
                break
            im = cv2.cvtColor(rgb(buf), cv2.COLOR_BGR2GRAY)
            if prev is None:
                prev = im
                continue
            stats = {}
            for k, (x, y, u, v) in {
                "left": (25, 424, 215, 618),
                "static": (475, 490, 850, 605),
            }.items():
                a = prev[y:v, x:u].copy()
                b = im[y:v, x:u].copy()
                pts = cv2.goodFeaturesToTrack(a, 100, 0.008, 4)
                if pts is None or len(pts) < 5:
                    raise ValueError("insufficient visible points")
                nxt, ok, _ = cv2.calcOpticalFlowPyrLK(a, b, pts, None)
                rev, back, _ = cv2.calcOpticalFlowPyrLK(b, a, nxt, None)
                good = (
                    (ok.ravel() > 0)
                    & (back.ravel() > 0)
                    & (np.linalg.norm((rev - pts).reshape(-1, 2), axis=1) < 0.65)
                )
                delta = np.linalg.norm((nxt - pts).reshape(-1, 2)[good], axis=1)
                if len(delta) < 4:
                    raise ValueError("flow")
                stats[k] = dict(
                    n=len(delta),
                    median_px=np.median(delta),
                    p90_px=np.percentile(delta, 90),
                )
            out.append(dict(t_s=t - origin, **stats))
            prev = im
    q0 = np.array(report["reply"]["actual_q"][:6])
    q1 = np.median(
        [a["state"]["q"][:6] for a in load(L / "still/records.json")["records"]], axis=0
    )
    return dict(
        kind="normal completion only",
        time_reference="reply_time",
        delta_fk_mm=(fk(0, q1)[0] - fk(0, q0)[0]) * 1000,
        flow=out,
        post_frame_median_max_px={
            k: max(row[k]["median_px"] for row in out if row["t_s"] > 0.04)
            for k in ["left", "static"]
        },
        stop_command_sent=False,
    )


def run():
    r = load(Z / "records.json")["records"]
    assert r[0]["serial"] == r[-1]["serial"] == "CONFIGURE_DEVICE_SERIAL"
    assert (
        r[-1]["stopped"]
        and not r[-1]["errors"]
        and not load(Z / "handoff.json")["remaining"]
    )
    for n, h in r[-1]["sha256"].items():
        assert digest(Z / n) == h
    samples = r[7]["states"]
    q = np.array([x["q"] for _, x in samples])
    g = np.array([x["grips"] for _, x in samples])
    assert (
        abs(q).max() < 0.06
        and abs(g).max() < 0.008
        and abs(r[7]["after"]["lift_m"] - 0.50) < 0.004
    )
    p = profile()["slopes_mm_per_100_and_intercept"]
    n = np.r_[-np.array(p[:2]) / 100, 1.0]
    n /= np.linalg.norm(n)
    stats = {}
    for k in ["left_world", "right_world"]:
        seq = r[7]["static_wrench"][k]["values"]
        assert all(a[2] == "world" for a in seq)
        f = np.array([a[3:6] for a in seq])
        t = np.array([a[1] for a in seq])
        raw = np.array([a[0] for a in seq])
        stats[k] = dict(
            n=len(t),
            duration_s=t[-1] - t[0],
            max_receipt_gap_ms=max(np.diff(raw)) * 1000,
            z_median=np.median(f[:, 2]),
            z_min_max=np.percentile(f[:, 2], [0, 100]),
            sigma=np.std(f @ n),
            detector=change(t, f @ n),
        )
    result = dict(
        serial=r[0]["serial"],
        session=r[0]["session"],
        series=stats,
        q_count=len(q),
        max_q_span_rad=np.ptp(q, axis=0).max(),
        final=r[7]["after"],
        recording=r[-1],
        prior_video=drift(),
        captured_contact=False,
        calibrated_force_N=None,
        independent_stopping_distance_mm=None,
        contact_z_mm=None,
        update_z_mm=None,
        physical_release=False,
    )
    save(ROOT / "v006_result.json", result)
    print(stats)
    print(
        result["prior_video"]["delta_fk_mm"],
        result["prior_video"]["post_frame_median_max_px"],
    )
    zpath = ROOT / "v006_zero.zip"
    if not zpath.exists():
        with zipfile.ZipFile(zpath, "x") as z:
            for f in Z.iterdir():
                z.write(f, "v006_zero/" + f.name)
            z.write(S / "v006_zero.py", "v006_zero.py")
    with zipfile.ZipFile(zpath) as z:
        assert z.testzip() is None
        for f in Z.iterdir():
            assert hashlib.sha256(z.read("v006_zero/" + f.name)).hexdigest() == digest(
                f
            )
        video(z, "v006_zero")


if __name__ == "__main__":
    run()
