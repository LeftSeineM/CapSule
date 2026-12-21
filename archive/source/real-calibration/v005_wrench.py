"""Archive-only change point study. No live sensor or control calls.
All amplitudes are in raw signal units. No contact certification or stop output."""

from datasets import *

S = W / ".tmp/height65_dec19"
STAGES = ("v003_static", "v005_boot65", "v005_work65", "v005_zcheck")


def change(t, y, base=200):
    if (
        not np.isfinite(t).all()
        or not np.isfinite(y).all()
        or len(y) < base + 5
        or np.any(np.diff(t) <= 0)
    ):
        raise ValueError("invalid series")
    b = np.median(y[:base])
    scale = 1.4826 * np.median(abs(y[:base] - b))
    if scale < 1e-8:
        raise ValueError("invalid noise")
    # Diagnostic of persistent changes in stationary captures only.
    z = (y - b) / scale
    flag = np.zeros(len(y), dtype=bool)
    for i in range(base + 4, len(y)):
        window = z[i - 4 : i + 1]
        flag[i] = np.all(window > 5) or np.all(window < -5)
    ids = np.where(flag)[0]
    return dict(
        baseline=b,
        noise_mad_scaled=scale,
        first_sample=int(ids[0]) if len(ids) else None,
    )


def run():
    p = load(ROOT / "v004_height.json")["model"]["slopes_mm_per_100_and_intercept"]
    n = np.array([-p[0] / 100, -p[1] / 100, 1.0])
    n /= np.linalg.norm(n)
    out = []
    for tag in STAGES:
        path = S / tag / "records.json"
        rec = load(path)["records"]
        assert rec[0]["serial"] == "CONFIGURE_DEVICE_SERIAL"
        sample = next(v for v in rec if "static_wrench" in v)
        assert (
            np.max(np.abs(np.subtract(sample["before"]["q"], sample["after"]["q"])))
            < 0.005
        )
        for arm in ("left", "right"):
            rows = sample["static_wrench"][arm + "_world"]["values"]
            assert all(v[2] == "world" for v in rows)
            t = np.array([v[1] for v in rows])
            receive = np.array([v[0] for v in rows])
            y = np.array([v[3:6] for v in rows]) @ n
            a = change(t, y)
            stress = []
            for polarity in (-1, 1):
                for start in [250, 325, 400, 475, 550]:
                    u = y.copy()
                    u[start : start + 25] += polarity * 10 * a["noise_mad_scaled"]
                    idx = change(t, u)["first_sample"]
                    detected = idx is not None and start <= idx < start + 25
                    stress.append(
                        dict(
                            injected_at=start,
                            sign=polarity,
                            detected=detected,
                            receive_delay_ms=(
                                (receive[idx] - receive[start]) * 1000
                                if detected
                                else None
                            ),
                        )
                    )
            out.append(
                dict(
                    archive=tag,
                    arm=arm,
                    sha=digest(path),
                    n=len(t),
                    diagnostic=a,
                    stress=stress,
                )
            )
    delays = [k["receive_delay_ms"] for a in out for k in a["stress"] if k["detected"]]
    result = dict(
        estimated_normal_world_if_frames_aligned=n,
        rows=out,
        static_series=len(out),
        static_flags=sum(a["diagnostic"]["first_sample"] is not None for a in out),
        synthetic_steps=10 * len(out),
        detected=len(delays),
        simulated_receive_delay_p50_p95_max_ms=(
            np.percentile(delays, [50, 95, 100]) if delays else None
        ),
        force_calibrated=False,
        real_contact_count=0,
        stop_distance_mm=None,
        physical_release=False,
    )
    save(ROOT / "v005_wrench.json", result)
    print({k: v for k, v in result.items() if k != "rows"})


if __name__ == "__main__":
    run()
