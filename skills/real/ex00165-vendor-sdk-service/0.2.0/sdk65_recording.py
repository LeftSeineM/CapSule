"""One recording per trial. Borrow a live SDK client from the session owner.
No connection creation, heartbeat, robot.close(), mode changes or motor calls.
A stream fault ends the take. Starting another take requires a new directory.
"""
from pathlib import Path
from threading import Event, Thread
from time import time, monotonic
import json
import os
import pickle

SERIAL = os.environ.get("CAPSULE_EX001_SERIAL", "CONFIGURE_DEVICE_IDENTITY")
CAMERAS = {"head": "head_camera", "left_arm": "left_arm_camera", "right_arm": "right_arm_camera"}


class RecordingError(RuntimeError):
    pass


class Take:
    def __init__(self, client, directory):
        self.client = client
        self.root = Path(directory)
        self.raw = self.root / "sdk_camera_originals"
        self.stopped = Event()
        self.threads = []
        self.last = {}
        self.errors = {}
        self.stats = {k: {"frames": 0, "reconnects": 0, "max_gap": 0.0} for k in CAMERAS}
        self.started = False
        self.sealed = False

    def start(self, timeout=8.0):
        if self.started or self.stopped.is_set():
            raise RecordingError("take is single-use")
        if self.client.system.get_static_info(timeout=2).device_sn != SERIAL:
            raise RecordingError("wrong serial")
        self.raw.mkdir(exist_ok=False, parents=True)
        self.started = True
        try:
            for k in CAMERAS:
                t = Thread(target=self._capture, args=(k,), daemon=True)
                t.start()
                self.threads.append(t)
            end = monotonic() + timeout
            while not self.stopped.is_set() and monotonic() < end:
                if self.healthy():
                    return self
                self.stopped.wait(.01)
            raise RecordingError("streams did not start: " + str(self.errors))
        except BaseException:
            self.finish()
            raise

    def _capture(self, k):
        stream = None
        stats = self.stats[k]
        try:
            cam = getattr(self.client, CAMERAS[k])
            stream = cam.get_rgb_video_stream() if k == "head" else cam.get_video_stream()
            stem = k + "_rgb_stream"
            with (self.raw / (stem + ".pkl")).open("xb") as binary, \
                 (self.raw / (stem + "_timestamps.jsonl")).open("xb") as index:
                for msg in stream:
                    if self.stopped.is_set():
                        break
                    wall = time()
                    stamp = msg.header.stamp
                    ns = stamp.sec * 10**9 + stamp.nanosec
                    data = bytes(msg.data)
                    # EX001 head camera pads some complete frames with NULs.
                    # Validate the EOI marker, but archive the original bytes.
                    if not (data.startswith(b"\xff\xd8") and data.rstrip(b"\0").endswith(b"\xff\xd9")):
                        raise RecordingError("incomplete JPEG")
                    if not 0 <= stamp.nanosec < 10**9 or not 0 <= wall - ns/1e9 <= .30:
                        raise RecordingError("invalid exposure time")
                    previous = self.last.get(k)
                    if previous is not None:
                        gap = wall - previous[0]
                        if ns <= previous[1] or not 0 < gap <= .95:
                            raise RecordingError("timestamp regression or capture gap")
                        stats["max_gap"] = max(stats["max_gap"], gap)
                    row = {"wall": wall, "frame": stats["frames"],
                           "stamp": {"sec": stamp.sec, "nanosec": stamp.nanosec}}
                    pickle.dump((wall, data), binary, protocol=pickle.HIGHEST_PROTOCOL)
                    binary.flush()
                    index.write((json.dumps(row) + "\n").encode())
                    index.flush()
                    stats.setdefault("first_wall_s", wall)
                    stats["last_wall_s"] = wall
                    stats["frames"] += 1
                    self.last[k] = (wall, ns, monotonic())
                if not self.stopped.is_set():
                    raise RecordingError("stream ended unexpectedly")
                os.fsync(binary.fileno())
                os.fsync(index.fileno())
        except Exception as exc:
            self.errors[k] = repr(exc)
            self.stopped.set()
        finally:
            if stream is not None:
                try:
                    stream.close()
                except Exception as exc:
                    self.errors[k] = repr(exc)
                    self.stopped.set()

    def healthy(self):
        if self.stopped.is_set() or self.errors or len(self.last) != 3:
            return False
        samples = list(self.last.values())
        now = monotonic()
        return all(0 <= now - s[2] < .30 for s in samples) and not self.stopped.is_set()

    def finish(self, timeout=3.0):
        if not self.started or self.sealed:
            raise RecordingError("not an open take")
        self.stopped.set()
        until = monotonic() + timeout
        for t in self.threads:
            t.join(max(0., until - monotonic()))
        if any(t.is_alive() for t in self.threads):
            raise RecordingError("camera stream still blocked; client left intact")
        report = dict(serial=SERIAL, cameras=self.stats, errors=self.errors, all_threads_stopped=True,
                      complete=not self.errors and all(v["frames"] for v in self.stats.values()))
        with (self.root / "stream_capture_summary.json").open("x", encoding="utf8") as f:
            json.dump(report, f, indent=2)
        self.sealed = True
        return report
