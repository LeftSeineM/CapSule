"""Standalone archive viewer: pip install mujoco numpy. Read-only local files."""

import argparse, os, queue, time, json
from pathlib import Path
import numpy as np
import mujoco as mj

P = Path(os.environ.get("CAPSULE_REPLAY_DIR", Path(__file__).resolve().parent))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--track", type=int, choices=[1, 2, 3], default=3)
    parser.add_argument(
        "--event", type=int, default=1, help="1-based action number within track"
    )
    parser.add_argument(
        "--verify",
        action="store_true",
        help="Load model and verify all saved joint endpoints without a window",
    )
    args = parser.parse_args()
    model = mj.MjModel.from_xml_path(str(P / "scene.xml"))
    data = mj.MjData(model)

    def load(i):
        a = dict(np.load(P / f"track{i}.npz", allow_pickle=False))
        meta = json.loads((P / f"track{i}.json").read_bytes())
        assert a["qpos"].shape == (len(a["times"]), model.nq)
        assert np.all(np.diff(a["times"]) > 0) and np.isfinite(a["qpos"]).all()
        return a["times"], a["qpos"], meta["events"]

    tracks = [load(i) for i in (1, 2, 3)]

    def pose(src, t):
        times, q, _ = tracks[src]
        j = np.clip(np.searchsorted(times, t), 0, len(times) - 1)
        data.qpos[:] = q[j]
        mj.mj_forward(model, data)

    if args.verify:
        for i, (times, q, events) in enumerate(tracks):
            for event in events:
                pose(i, event["t1"])
                actual = data.qpos[:16].reshape(2, 8)
                assert np.allclose(event["measure"]["q"], actual[:, :6].flatten())
                assert np.allclose(
                    event["measure"]["grips"], actual[:, 6] - actual[:, 7] + 0.13
                )
            print("OK", i + 1, len(events), times[-1])
        return
    import mujoco.viewer as viewer

    pending = queue.SimpleQueue()
    src = args.track - 1
    if not 1 <= args.event <= len(tracks[src][2]):
        parser.error("event out of range")
    t = tracks[src][2][args.event - 1]["t0"]
    speed = 1.0
    paused = True
    skip = True
    with viewer.launch_passive(model, data, key_callback=pending.put) as handle:
        handle.cam.lookat[:] = [0.55, 0, 0.85]
        handle.cam.distance = 1.25
        handle.cam.azimuth = 12
        handle.cam.elevation = -35
        last = time.monotonic()
        while handle.is_running():
            now = time.monotonic()
            delta = min(0.10, now - last)
            last = now
            while not pending.empty():
                key = pending.get()
                if key in (49, 50, 51):
                    src = key - 49
                    t = tracks[src][2][0]["t0"]
                    paused = True
                if key == 32:
                    paused = not paused
                if key == 83:
                    skip = not skip
                if key == 44:
                    paused = True
                    t -= 1 / 30
                if key == 46:
                    paused = True
                    t += 1 / 30
                if key == 78:
                    t = next(
                        (e["t0"] for e in tracks[src][2] if e["t0"] > t + 0.05), 0.0
                    )
                if key == 80:
                    t = next(
                        (
                            e["t0"]
                            for e in reversed(tracks[src][2])
                            if e["t0"] < t - 0.05
                        ),
                        0.0,
                    )
                if key == 45:
                    speed = max(0.125, speed / 2)
                if key == 61:
                    speed = min(4.0, speed * 2)
                if key in (49, 50, 51, 32, 83, 78, 80, 45, 61):
                    print(
                        "track",
                        src + 1,
                        "time",
                        round(t, 2),
                        "paused",
                        paused,
                        "speed",
                        speed,
                        "skip waits",
                        skip,
                        flush=True,
                    )
            if not paused:
                t += delta * speed
                if skip:
                    for e in tracks[src][2]:
                        if t < e["t0"] - 0.25:
                            t = e["t0"] - 0.25
                            break
                        if t <= e["t1"] + 0.50:
                            break
                    else:
                        paused = True
            t = np.clip(t, 0, tracks[src][0][-1])
            if t >= tracks[src][0][-1]:
                paused = True
            with handle.lock():
                pose(src, t)
            handle.sync()
            time.sleep(0.008)


if __name__ == "__main__":
    main()
