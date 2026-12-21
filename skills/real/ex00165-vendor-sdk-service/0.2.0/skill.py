"""Lean EX001 SDK entry for staged observation and continuous movement.

This service owns one vendor SDK connection and one recording. It deliberately has
no review certificate, four-camera synchronization, timestamp gate, or ROS action
client. Timing and image metadata are recorded for diagnosis and never veto motion.
Real manufacturer limits, one-owner exclusion, grip feedback, gross following-error
abort, and endpoint trim remain in the local loop.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
import math
import os
import pickle
import signal
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Event, Lock, Thread

import numpy as np

from sdk65_runtime import Fault, NAME, ROOT, SERIAL, ensure, exclusive_start, locked


HERE = Path(__file__).resolve().parent
LIMITS = np.asarray(json.loads((HERE / "calibration.json").read_bytes())["limits"], dtype=float)
ORDER = tuple(
    [f"left_arm_joint{i}" for i in range(1, 7)]
    + [f"right_arm_joint{i}" for i in range(1, 7)]
    + ["left_arm_gripper", "right_arm_gripper", "lift_joint", "head_pitch_joint", "head_yaw_joint"]
)
ARM_KEYS = ("left", "right")
ACTIVE = {"left": list(range(6)), "right": list(range(6, 12)), "both": list(range(12))}

JOINT_TARGET_MARGIN = 0.001
MAX_JOINT_RATE = 0.80
MAX_TRAJECTORY_STEP = 0.030
START_REBASE_MAX = 0.12
GRIP_LOW, GRIP_HIGH = -0.02, 0.87
DEFAULT_GRIP_HOLD = 0.06
DEFAULT_PERIOD = 0.035
DEFAULT_ACCURACY = 0.008
DEFAULT_SETTLE = 0.16
DEFAULT_FOLLOW_LIMIT = 0.16
TRIM_TICKS = 5


class LeanError(RuntimeError):
    pass


def _require(condition, message):
    if not condition:
        raise LeanError(message)


def _number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _stamp(msg):
    try:
        header = msg.header.stamp
        return float(header.sec) + float(header.nanosec) * 1e-9
    except Exception:
        return None


def _sha(data):
    return hashlib.sha256(data).hexdigest()


def _jsonable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, Path):
        return str(value)
    raise TypeError(f"not JSON serializable: {type(value).__name__}")


class LeanTake:
    """Three raw streams stay open for the whole run. Timestamp anomalies are data."""

    CAMERAS = {"head": "head_camera", "left_arm": "left_arm_camera", "right_arm": "right_arm_camera"}

    def __init__(self, client, directory):
        self.client = client
        self.root = Path(directory)
        self.raw = self.root / "sdk_camera_originals"
        self.stop_event = Event()
        self.threads = []
        self.errors = {}
        self.last = {}
        self.latest = {}
        self.streams = {}
        self.started = False
        self.sealed = False
        self.stats = {
            key: {"frames": 0, "clock_outliers": 0, "max_gap": 0.0}
            for key in self.CAMERAS
        }

    def start(self, timeout=0.8):
        _require(not self.started and not self.sealed, "take is single-use")
        info = self.client.system.get_static_info(timeout=2)
        _require(getattr(info, "device_sn", None) == SERIAL, "wrong robot serial")
        self.raw.mkdir(parents=True, exist_ok=False)
        self.started = True
        for key in self.CAMERAS:
            thread = Thread(target=self._capture, args=(key,), daemon=True, name="record-" + key)
            thread.start()
            self.threads.append(thread)
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            if all(key in self.latest or key in self.errors for key in self.CAMERAS):
                break
            time.sleep(0.02)
        return self

    def _capture(self, key):
        stream = None
        stats = self.stats[key]
        try:
            camera = getattr(self.client, self.CAMERAS[key])
            stream = camera.get_rgb_video_stream() if key == "head" else camera.get_video_stream()
            self.streams[key] = stream
            stem = key + "_rgb_stream"
            with (self.raw / (stem + ".pkl")).open("xb") as binary, (
                self.raw / (stem + "_timestamps.jsonl")
            ).open("xb") as index:
                for msg in stream:
                    if self.stop_event.is_set():
                        break
                    wall = time.time()
                    stamp_ns = _stamp(msg)
                    data = bytes(msg.data)
                    if not (data.startswith(b"\xff\xd8") and data.rstrip(b"\0").endswith(b"\xff\xd9")):
                        raise LeanError("incomplete JPEG")
                    previous = self.last.get(key)
                    if previous is not None:
                        gap = wall - previous[0]
                        stats["max_gap"] = max(stats["max_gap"], gap)
                    clock_outlier = (
                        stamp_ns is None
                        or not 0 <= wall - stamp_ns <= 0.30
                    )
                    if clock_outlier:
                        stats["clock_outliers"] += 1
                    frame = stats["frames"]
                    row = {
                        "wall": wall,
                        "frame": frame,
                        "stamp_s": stamp_ns,
                        "clock_outlier": clock_outlier,
                    }
                    pickle.dump((wall, data), binary, protocol=pickle.HIGHEST_PROTOCOL)
                    binary.flush()
                    index.write((json.dumps(row) + "\n").encode())
                    index.flush()
                    stats["frames"] += 1
                    stats.setdefault("first_wall_s", wall)
                    stats["last_wall_s"] = wall
                    self.last[key] = (wall, stamp_ns, time.monotonic())
                    self.latest[key] = (frame, wall, data, stamp_ns)
                if not self.stop_event.is_set():
                    self.errors[key] = "stream ended"
                os.fsync(binary.fileno())
                os.fsync(index.fileno())
        except Exception as exc:
            if not self.stop_event.is_set():
                self.errors[key] = str(exc)
        finally:
            if stream is not None:
                try:
                    stream.close()
                except Exception as exc:
                    self.errors.setdefault(key, "close: " + str(exc))

    def healthy(self):
        if not self.started or self.sealed or self.errors:
            return False
        if len(self.latest) != len(self.CAMERAS):
            return False
        now = time.monotonic()
        return all(0 <= now - self.last[k][2] < 0.5 for k in self.CAMERAS)

    def summary(self):
        return {
            "root": str(self.root),
            "healthy": self.healthy(),
            "errors": dict(self.errors),
            "cameras": json.loads(json.dumps(self.stats)),
            "sealed": self.sealed,
        }

    def finish(self, timeout=3.0):
        if not self.started or self.sealed:
            return self.summary()
        self.stop_event.set()
        for stream in self.streams.values():
            try:
                stream.close()
            except Exception:
                pass
        until = time.monotonic() + timeout
        for thread in self.threads:
            thread.join(max(0.0, until - time.monotonic()))
        report = {
            "serial": SERIAL,
            "cameras": json.loads(json.dumps(self.stats)),
            "errors": dict(self.errors),
            "all_threads_stopped": not any(thread.is_alive() for thread in self.threads),
            "complete": not self.errors and all(v["frames"] > 0 for v in self.stats.values()),
        }
        with (self.root / "stream_capture_summary.json").open("x", encoding="utf8") as f:
            json.dump(report, f, indent=2)
        self.sealed = True
        return report


class LeanRobot:
    """One SDK owner, one continuous take, staged snapshots and smooth arm commands."""

    CAMERA_GET = {
        "head": ("head_camera", "get_rgb_image", ".jpg"),
        "depth": ("head_camera", "get_depth_image", ".bin"),
        "left": ("left_arm_camera", "get_raw_image", ".jpg"),
        "right": ("right_arm_camera", "get_raw_image", ".jpg"),
    }
    TAKE_TO_VIEW = {"head": "head", "left_arm": "left", "right_arm": "right"}

    def __init__(
        self,
        owner,
        *,
        sdk=None,
        root=ROOT,
        take_name=None,
        auto_record=True,
    ):
        self.owner = owner
        self.client = owner.client
        self.root = Path(root)
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        info = self.client.system.get_static_info(timeout=2)
        _require(getattr(info, "device_sn", None) == SERIAL, "wrong robot serial")
        self.session = owner.session
        self._sdk_module = sdk
        self._op_lock = Lock()
        self._io_lock = Lock()
        self._log_lock = Lock()
        self.stop_event = Event()
        self.busy = False
        self.control_ready = False
        self.closed = False
        self.recording_error = None
        self.take = None
        self.take_name = take_name
        if auto_record:
            try:
                self.start_recording()
            except Exception as exc:
                self.recording_error = str(exc)
        self._journal("service_start", recording=self.recording_summary())

    def start_recording(self):
        with self._op_lock:
            _require(not self.closed, "service closed")
            if self.take is None:
                name = self.take_name or ("lean65-" + time.strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:4])
                _require(bool(NAME.fullmatch(name)), "invalid take name")
                self.take = LeanTake(self.client, Path(getattr(self.owner, "base", self.root)) / name).start()
                self._journal("recording_started", root=str(self.take.root))
            return self.take.summary()

    def sdk(self):
        if self._sdk_module is None:
            from x2robot import sdk as sdk_module

            self._sdk_module = sdk_module
        return self._sdk_module

    def _journal(self, event, **fields):
        row = {"wall": time.time(), "mono": time.monotonic(), "event": event, **fields}
        with self._log_lock, (self.root / "lean.jsonl").open("a", encoding="utf8") as f:
            f.write(json.dumps(row, allow_nan=False, ensure_ascii=False, default=_jsonable) + "\n")

    def recording_summary(self):
        if self.take is not None:
            return self.take.summary()
        return {"healthy": False, "sealed": False, "error": self.recording_error, "cameras": {}}

    def status(self):
        return {
            "ok": True,
            "service": "sdk65-lean",
            "session": self.session,
            "serial": SERIAL,
            "busy": self.busy,
            "closed": self.closed,
            "control_ready": self.control_ready,
            "elapsed_s": round(time.monotonic() - getattr(self, "_started", time.monotonic()), 3),
            "recording": self.recording_summary(),
        }

    def _ensure_control(self):
        if self.control_ready:
            return
        sdk = self.sdk()
        joint_mode = sdk.ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS
        # An old joint mode can survive the previous SDK work session.
        reply = self.client.system.set_work_mode(
            sdk.RobotModeParam(mode=sdk.RobotWorkMode.SDK), timeout=4
        )
        _require(getattr(reply, "is_success", False) is True, "SDK work mode rejected")
        reply = self.client.robot_control.set_manipulator_control_mode(
            sdk.ManipulatorControlModeParam(mode=joint_mode), timeout=4
        )
        _require(getattr(reply, "is_success", False) is True, "SDK joint mode rejected")
        mode = self.client.robot_control.get_manipulator_control_mode(timeout=1).mode
        _require(mode == joint_mode, "joint control mode is not active")
        self.control_ready = True
        self._journal("control_ready")

    def _read_state(self, timeout=0.8):
        msg = self.client.state.get_all_joint_states(timeout=timeout)
        values = dict(zip(msg.name, msg.position, strict=True))
        missing = [key for key in ORDER if key not in values]
        _require(not missing, "incomplete joint feedback: " + ",".join(missing))
        q = np.asarray([values[key] for key in ORDER[:12]], dtype=float)
        grips = np.asarray([values[ORDER[12]], values[ORDER[13]]], dtype=float)
        _require(np.isfinite(q).all() and np.isfinite(grips).all(), "invalid joint feedback")
        return q, grips, values

    def state_payload(self, q=None, grips=None, raw=None):
        if q is None:
            q, grips, raw = self._read_state()
        positions = {key: float(raw[key]) for key in ORDER if key in raw}
        return {
            "q": q.tolist(),
            "grips": grips.tolist(),
            "positions": positions,
            "lift_m": float(raw.get("lift_joint")) if raw.get("lift_joint") is not None else None,
            "head_pitch_rad": float(raw.get("head_pitch_joint")) if raw.get("head_pitch_joint") is not None else None,
            "head_yaw_rad": float(raw.get("head_yaw_joint")) if raw.get("head_yaw_joint") is not None else None,
        }

    def _save_capture(self, view, data):
        suffix = self.CAMERA_GET[view][2]
        folder = self.root / "captures"
        folder.mkdir(mode=0o700, parents=True, exist_ok=True)
        path = folder / (uuid.uuid4().hex + suffix)
        path.write_bytes(data)
        return {"view": view, "path": str(path), "bytes": len(data), "sha256": _sha(data)}

    def _capture_one(self, view):
        _require(view in self.CAMERA_GET, "unknown view: " + str(view))
        service, method, suffix = self.CAMERA_GET[view]
        received = time.time()
        try:
            message = getattr(getattr(self.client, service), method)(timeout=2.0)
            data = bytes(message.data)
            if suffix == ".jpg":
                _require(
                    data.startswith(b"\xff\xd8") and data.rstrip(b"\0").endswith(b"\xff\xd9"),
                    "invalid JPEG from " + view,
                )
            else:
                _require(data.find(b"\x89PNG\r\n\x1a\n") >= 0, "invalid depth PNG")
            stamp = _stamp(message)
            result = self._save_capture(view, data)
            result.update(
                source="sdk",
                received_s=received,
                stamp_s=stamp,
                clock_age_s=None if stamp is None else received - stamp,
            )
            return result, data
        except Exception as exc:
            fallback = None
            if self.take is not None:
                for name, alias in self.TAKE_TO_VIEW.items():
                    if alias == view and name in self.take.latest:
                        fallback = self.take.latest[name]
                        break
            if fallback is None:
                raise LeanError(f"{view}: {exc}")
            _, wall, data, stamp = fallback
            result = self._save_capture(view, data)
            result.update(
                source="recording_latest",
                received_s=received,
                stamp_s=stamp,
                recorded_s=wall,
                read_error=str(exc),
            )
            return result, data

    def observe(self, views=None, include_images=False):
        views = list(self.CAMERA_GET) if views is None else list(views)
        _require(views and len(views) == len(set(views)), "views must be nonempty and unique")
        for view in views:
            _require(view in self.CAMERA_GET, "unknown view: " + str(view))
        with self._op_lock:
            start = time.monotonic()
            q, grips, raw = self._read_state()
            frames = {}
            payloads = {}
            errors = {}
            with ThreadPoolExecutor(max_workers=min(4, len(views))) as pool:
                jobs = {view: pool.submit(self._capture_one, view) for view in views}
                for view, job in jobs.items():
                    try:
                        meta, data = job.result()
                        frames[view] = meta
                        payloads[view] = data
                    except Exception as exc:
                        errors[view] = str(exc)
            if include_images:
                for view, data in payloads.items():
                    frames[view]["base64"] = base64.b64encode(data).decode("ascii")
            result = {
                "ok": True,
                "session": self.session,
                "state": self.state_payload(q, grips, raw),
                "frames": frames,
                "errors": errors,
                "recording": self.recording_summary(),
                "elapsed_s": round(time.monotonic() - start, 3),
            }
            self._journal("observe", views=views, errors=errors, elapsed_s=result["elapsed_s"])
            return result

    def _home_exit_samples(self, q, side):
        _require(side in ACTIVE, "side must be left, right or both")
        target = q.copy()
        indices = ACTIVE[side]
        for index in indices:
            axis = index % 6
            if axis in (1, 2):
                low, high = LIMITS[0, axis], LIMITS[1, axis]
                target[index] = min(high - 0.004, max(low + 0.004, target[index]))
        ticks = 20
        rows = []
        for step in range(ticks + 1):
            t = step / ticks
            blend = t**3 * (10 + t * (-15 + 6 * t))
            rows.append(q + (target - q) * blend)
        return np.asarray(rows)

    def _prepare_path(self, command, q, grips):
        side = command.get("side")
        _require(side in ACTIVE, "side must be left, right or both")
        raw_path = command.get("samples")
        _require(isinstance(raw_path, list) and 2 <= len(raw_path) <= 2000, "samples must have 2..2000 rows")
        path = np.asarray(raw_path, dtype=float)
        _require(path.shape == (len(raw_path), 12) and np.isfinite(path).all(), "samples must be N x 12 finite")
        period = command.get("period_s", DEFAULT_PERIOD)
        _require(_number(period) and 0.020 <= period <= 0.060, "period_s must be 0.020..0.060")
        active = np.asarray(ACTIVE[side], dtype=int)
        lo = np.asarray([LIMITS[0, k % 6] for k in range(12)], dtype=float)[active]
        hi = np.asarray([LIMITS[1, k % 6] for k in range(12)], dtype=float)[active]
        targets = path[:, active]
        _require(np.all(targets >= lo) and np.all(targets <= hi), "target outside SDK joint limits")
        if len(targets) > 1:
            previous = np.vstack([q[active][None, :], targets[:-1]])
            step = targets - previous
            _require(
                not np.any((targets < lo + JOINT_TARGET_MARGIN) & (step < -1e-9))
                and not np.any((targets > hi - JOINT_TARGET_MARGIN) & (step > 1e-9)),
                "planned points too close to joint limits",
            )
        max_rate = float(command.get("max_joint_rate_rad_s", MAX_JOINT_RATE))
        _require(_number(max_rate) and 0.10 <= max_rate <= 1.00, "max_joint_rate_rad_s must be 0.10..1.00")
        allowed_step = max_rate * period
        original = path.copy()
        if len(original) > 1:
            largest = float(np.max(np.abs(np.diff(original[:, active], axis=0))))
            _require(largest <= allowed_step + 1e-9, "path exceeds max_joint_rate_rad_s")
        delta = q[active] - original[0, active]
        if np.max(np.abs(delta)) > START_REBASE_MAX:
            raise LeanError("stale trajectory start; observe and plan again")
        if len(original) > 1 and np.max(np.abs(delta)) > 1e-6:
            ramp_n = max(
                1,
                int(math.ceil(1.875 * float(np.max(np.abs(delta))) / allowed_step)),
            )
            ramp = []
            for j in range(1, ramp_n + 1):
                t = j / ramp_n
                blend = t**3 * (10 + t * (-15 + 6 * t))
                row = original[0].copy()
                row[active] = original[0, active] + (q[active] - original[0, active]) * blend
                ramp.append(row)
            path = np.vstack([ramp, original[1:]])
        grip_ranges = command.get("grip_ranges")
        if grip_ranges is None:
            ranges = [
                [max(GRIP_LOW, float(g) - DEFAULT_GRIP_HOLD), min(GRIP_HIGH, float(g) + DEFAULT_GRIP_HOLD)]
                for g in grips
            ]
        else:
            _require(
                isinstance(grip_ranges, list)
                and len(grip_ranges) == 2
                and all(
                    isinstance(r, list)
                    and len(r) == 2
                    and all(_number(v) for v in r)
                    and GRIP_LOW <= r[0] < r[1] <= GRIP_HIGH
                    for r in grip_ranges
                ),
                "valid grip_ranges is required",
            )
            ranges = grip_ranges
        accuracy = float(command.get("accuracy_rad", DEFAULT_ACCURACY))
        _require(_number(accuracy) and 0.001 <= accuracy <= 0.025, "accuracy_rad must be 0.001..0.025")
        follow = float(command.get("follow_limit_rad", DEFAULT_FOLLOW_LIMIT))
        _require(_number(follow) and 0.06 <= follow <= 0.35, "follow_limit_rad must be 0.06..0.35")
        return {
            "side": side,
            "path": path,
            "period_s": period,
            "active": active,
            "grip_ranges": ranges,
            "accuracy_rad": accuracy,
            "follow_limit_rad": follow,
            "max_joint_rate_rad_s": max_rate,
            "trim_rounds": max(0, min(5, int(command.get("trim_rounds", 3)))),
        }

    def _send_arm_targets(self, sdk, arm_names, row):
        messages = {
            arm: sdk.JointPositions(positions=row[6 * idx:6 * idx + 6].tolist())
            for idx, arm in enumerate(ARM_KEYS)
            if arm in arm_names
        }
        with ThreadPoolExecutor(max_workers=len(messages)) as pool:
            jobs = [
                (arm, pool.submit(getattr(self.client, arm + "_arm").set_joint_positions, msg, timeout=0.6))
                for arm, msg in messages.items()
            ]
            for arm, job in jobs:
                reply = job.result()
                _require(getattr(reply, "is_success", False) is True, arm + " joint command rejected")

    def _run_planned(self, plan, initial):
        q0, g0, raw0 = initial
        path = plan["path"]
        active = plan["active"]
        period = plan["period_s"]
        arm_names = ("left", "right") if plan["side"] == "both" else (plan["side"],)
        sdk = self.sdk()
        shared = {
            "done": Event(),
            "target": q0.copy(),
            "fault": None,
            "max_follow": 0.0,
            "last_actual": q0.copy(),
            "last_grips": g0.copy(),
        }
        lift0 = float(raw0.get("lift_joint", 0.5))
        ranges = plan["grip_ranges"]

        def monitor():
            failures = 0
            while not shared["done"].is_set():
                if self.stop_event.is_set():
                    shared["fault"] = "stopped by operator"
                    return
                try:
                    q, grips, raw = self._read_state(timeout=0.5)
                    failures = 0
                except Exception as exc:
                    failures += 1
                    if failures >= 3:
                        shared["fault"] = "feedback read failed: " + str(exc)
                        return
                    shared["done"].wait(0.04)
                    continue
                err = float(np.max(np.abs(q[active] - shared["target"][active])))
                shared["max_follow"] = max(shared["max_follow"], err)
                if err > plan["follow_limit_rad"]:
                    shared["fault"] = (
                        f"following error {err:.4f} rad exceeds {plan['follow_limit_rad']:.4f}"
                    )
                    return
                for j, (low, high) in enumerate(ranges):
                    if not low <= float(grips[j]) <= high:
                        shared["fault"] = f"grip changed: {float(grips[j]):.4f} outside [{low:.3f}, {high:.3f}]"
                        return
                lift = float(raw.get("lift_joint", lift0))
                if abs(lift - lift0) > 0.015:
                    shared["fault"] = f"lift moved: {lift:.4f}"
                    return
                shared["last_actual"] = q.copy()
                shared["last_grips"] = grips.copy()
                shared["done"].wait(0.045)

        def wait_until(deadline, shared_state):
            while True:
                if self.stop_event.is_set() or shared_state["fault"]:
                    raise LeanError(shared_state["fault"] or "stopped by operator")
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return -remaining
                time.sleep(min(0.008, remaining))

        def send_rows(rows, start_time):
            lateness = 0.0
            for index, row in enumerate(rows):
                late = wait_until(start_time + index * period, shared)
                lateness = max(lateness, late)
                shared["target"][active] = row[active]
                self._send_arm_targets(sdk, arm_names, row)
                if index % 12 == 0:
                    self._journal(
                        "sample",
                        index=index,
                        target=row[active].round(6).tolist(),
                        actual=shared["last_actual"][active].round(6).tolist(),
                    )
            return lateness

        watcher = Thread(target=monitor, daemon=True, name="lean-feedback-monitor")
        watcher.start()
        sent = 0
        lateness = 0.0
        trim_rounds = 0
        command_target = path[-1].copy()
        desired = path[-1].copy()
        try:
            lateness = max(lateness, send_rows(path, time.monotonic()))
            sent += len(path)
            settle_s = float(plan.get("settle_s", DEFAULT_SETTLE))
            stop_wait = time.monotonic() + settle_s
            while time.monotonic() < stop_wait:
                wait_until(stop_wait, shared)
            for _ in range(plan["trim_rounds"]):
                actual, grips, _ = self._read_state()
                residual = desired[active] - actual[active]
                if float(np.max(np.abs(residual))) <= plan["accuracy_rad"]:
                    break
                # Integral trim: move the commanded setpoint against persistent offset.
                correction = np.clip(residual, -0.028, 0.028)
                trial = command_target.copy()
                low = np.asarray([LIMITS[0, k % 6] for k in range(12)])[active] + 0.0005
                high = np.asarray([LIMITS[1, k % 6] for k in range(12)])[active] - 0.0005
                trial[active] = np.clip(command_target[active] + correction, low, high)
                if np.max(np.abs(trial[active] - command_target[active])) < 1e-4:
                    break
                rows = []
                for j in range(1, TRIM_TICKS + 1):
                    t = j / TRIM_TICKS
                    blend = t**3 * (10 + t * (-15 + 6 * t))
                    row = command_target.copy()
                    row[active] = command_target[active] + (trial[active] - command_target[active]) * blend
                    rows.append(row)
                lateness = max(lateness, send_rows(rows, time.monotonic()))
                sent += len(rows)
                command_target = trial
                trim_rounds += 1
                stop_wait = time.monotonic() + settle_s
                while time.monotonic() < stop_wait:
                    wait_until(stop_wait, shared)
            shared["done"].set()
            watcher.join(1.0)
            if shared["fault"]:
                raise LeanError(shared["fault"])
            actual, grips, _ = self._read_state()
            residual = desired[active] - actual[active]
            residual_max = float(np.max(np.abs(residual)))
            return {
                "outcome": "settled" if residual_max <= plan["accuracy_rad"] else "unsettled",
                "converged": residual_max <= plan["accuracy_rad"],
                "side": plan["side"],
                "active_axes": active.tolist(),
                "samples_sent": sent,
                "trim_rounds": trim_rounds,
                "max_follow_error_rad": round(shared["max_follow"], 5),
                "residual_rad": round(residual_max, 5),
                "residual_by_axis_rad": residual.round(5).tolist(),
                "max_lateness_s": round(lateness, 4),
                "target_q": desired.tolist(),
                "command_q": command_target.tolist(),
                "actual_q": actual.tolist(),
                "grips": grips.tolist(),
            }
        finally:
            shared["done"].set()
            if watcher.is_alive():
                watcher.join(0.6)

    def _execute_trajectory(self, command):
        q, grips, raw = self._read_state()
        plan = self._prepare_path(command, q, grips)
        plan["settle_s"] = max(0.04, min(0.8, float(command.get("settle_s", DEFAULT_SETTLE))))
        return self._run_planned(plan, (q, grips, raw))

    def _execute_segment(self, command):
        raw_side = command.get("side")
        side = {0: "left", 1: "right"}.get(raw_side, raw_side)
        _require(side in ACTIVE, "side must be 0/1 or left/right/both")
        path = np.asarray(command.get("path"), dtype=float)
        _require(
            path.ndim == 3
            and path.shape[1:] == (2, 6)
            and 2 <= len(path) <= 20
            and np.isfinite(path).all(),
            "segment path must be N x 2 x 6",
        )
        speed = command.get("speed")
        _require(_number(speed) and 0.02 <= speed <= 0.80, "segment speed must be 0.02..0.80 rad/s")
        period = float(command.get("period_s", DEFAULT_PERIOD))
        active = np.asarray(ACTIVE[side], dtype=int)
        rows = [path[0].reshape(12)]
        for a, b in zip(path, path[1:]):
            pair_delta = float(np.max(np.abs((b - a).reshape(12)[active])))
            duration = max(0.16, 1.875 * pair_delta / float(speed))
            ticks = max(3, int(math.ceil(duration / period)))
            for j in range(1, ticks + 1):
                t = j / ticks
                blend = t**3 * (10 + t * (-15 + 6 * t))
                rows.append((a + (b - a) * blend).reshape(12))
        grip_ranges = None
        if "grip" in command:
            _require(
                isinstance(command["grip"], list)
                and len(command["grip"]) == 2
                and all(_number(v) for v in command["grip"])
                and GRIP_LOW <= command["grip"][0] < command["grip"][1] <= GRIP_HIGH,
                "segment grip interval is invalid",
            )
            low, high = command["grip"]
            if side == "both":
                grip_ranges = [[low, high], [low, high]]
            else:
                _, current_grips, _ = self._read_state()
                grip_ranges = [
                    [
                        max(GRIP_LOW, float(g) - DEFAULT_GRIP_HOLD),
                        min(GRIP_HIGH, float(g) + DEFAULT_GRIP_HOLD),
                    ]
                    for g in current_grips
                ]
                grip_ranges[0 if side == "left" else 1] = [float(low), float(high)]
        normalized = {
            "kind": "trajectory",
            "side": side,
            "samples": [row.tolist() for row in rows],
            "period_s": period,
        }
        if grip_ranges is not None:
            normalized["grip_ranges"] = grip_ranges
        for key in (
            "accuracy_rad",
            "follow_limit_rad",
            "trim_rounds",
            "settle_s",
            "max_joint_rate_rad_s",
        ):
            if key in command:
                normalized[key] = command[key]
        return self._execute_trajectory(normalized)

    def _execute_paired(self, command):
        from paired_feedback_lean import run as paired_run

        def current():
            q, grips, raw = self._read_state()
            return q.reshape(2, 6), grips, raw

        def send(pair):
            row = np.zeros(12)
            row[:6] = pair[0]
            row[6:] = pair[1]
            self._send_arm_targets(self.sdk(), ("left", "right"), row)

        def stamp(event, **fields):
            self._journal(event, **fields)

        try:
            paired_run(command, current, send, stamp, _require)
        except Exception as exc:
            raise LeanError(str(exc)) from exc
        q, grips, raw = self._read_state()
        return {
            "outcome": "done",
            "actual_q": q.tolist(),
            "grips": grips.tolist(),
            "state": self.state_payload(q, grips, raw),
        }

    def _execute_grip(self, command):
        raw_side = command.get("side")
        side = {0: "left", 1: "right"}.get(raw_side, raw_side)
        _require(side in ACTIVE, "side must be left, right or both")
        target = command.get("radians", command.get("target"))
        _require(_number(target) and 0.0 <= target <= 0.80, "radians must be 0..0.80")
        settle = max(0.1, min(3.0, float(command.get("settle_s", 0.50))))
        sdk = self.sdk()
        arms = ("left", "right") if side == "both" else (side,)
        with ThreadPoolExecutor(max_workers=len(arms)) as pool:
            jobs = {
                arm: pool.submit(
                    getattr(self.client, arm + "_gripper").set_position,
                    sdk.GripperPosition(position=float(target)),
                    timeout=3.0,
                )
                for arm in arms
            }
            for arm, job in jobs.items():
                reply = job.result()
                _require(getattr(reply, "is_success", False) is True, arm + " gripper rejected")
        deadline = time.monotonic() + 3.5
        if self.stop_event.wait(settle):
            raise LeanError("stopped by operator")
        previous = None
        stable = 0
        indices = [ARM_KEYS.index(arm) for arm in arms]
        while time.monotonic() < deadline:
            q, grips, raw = self._read_state()
            if previous is not None and np.max(abs(grips[indices] - previous)) < .004:
                stable += 1
            else:
                stable = 0
            previous = grips[indices].copy()
            if stable >= 2 and time.monotonic() <= deadline:
                break
            if self.stop_event.wait(.08):
                raise LeanError("stopped by operator")
        else:
            raise LeanError("gripper did not settle before timeout")
        return {
            "outcome": "done",
            "side": side,
            "commanded_rad": float(target),
            "actual_grips": grips.tolist(),
            "state": self.state_payload(q, grips, raw),
        }

    def _execute_home(self):
        sdk = self.sdk()
        # Match the old successful entry: SDK work mode, native homing, then joint mode on demand.
        reply = self.client.system.set_work_mode(
            sdk.RobotModeParam(mode=sdk.RobotWorkMode.SDK), timeout=4
        )
        _require(getattr(reply, "is_success", False) is True, "SDK work mode rejected")
        reply = self.client.robot_control.homing(timeout=20)
        _require(getattr(reply, "is_success", False) is True, "homing rejected")
        self.control_ready = False
        until = time.monotonic() + 22.0
        q = None
        while time.monotonic() < until:
            q, grips, raw = self._read_state()
            if float(np.max(np.abs(q[:12]))) < 0.06:
                break
            time.sleep(0.10)
        else:
            q, grips, raw = self._read_state()
        joint_mode = sdk.ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS
        reply = self.client.robot_control.set_manipulator_control_mode(
            sdk.ManipulatorControlModeParam(mode=joint_mode), timeout=4
        )
        _require(getattr(reply, "is_success", False) is True, "SDK joint mode rejected after homing")
        mode = self.client.robot_control.get_manipulator_control_mode(timeout=1).mode
        _require(mode == joint_mode, "joint mode did not activate after homing")
        self.control_ready = True
        reply = self.client.head.set_pose(sdk.HeadPose(pitch=0.179474, yaw=0.0), timeout=3)
        _require(getattr(reply, "is_success", False) is True, "head working pose rejected")
        until = time.monotonic() + 3.0
        while time.monotonic() < until:
            q, grips, raw = self._read_state()
            pitch = float(raw.get("head_pitch_joint", 0.0))
            yaw = float(raw.get("head_yaw_joint", 0.0))
            if abs(pitch - 0.179474) < 0.003 and abs(yaw) < 0.003:
                break
            time.sleep(0.05)
        else:
            q, grips, raw = self._read_state()
        lift_ok = abs(float(raw.get("lift_joint", 0.0)) - 0.50) < 0.004
        if not lift_ok:
            reply = self.client.lift.set_lift_position(sdk.LiftPosition(position=0.50), timeout=8)
            _require(getattr(reply, "is_success", False) is True, "SDK lift command rejected")
            deadline = time.monotonic() + 12.0
            while time.monotonic() < deadline:
                q, grips, raw = self._read_state()
                if abs(float(raw.get("lift_joint", 0.0)) - 0.50) < 0.004:
                    lift_ok = True
                    break
                time.sleep(0.10)
        # Native homing normally closes the jaws. Make the reset aperture
        # explicit too, because an aborted open-gripper move can survive a
        # restart or a partial reset.
        if any(float(value) >= 0.35 for value in grips):
            for arm in ("left", "right"):
                reply = getattr(self.client, arm + "_gripper").set_position(
                    sdk.GripperPosition(position=0.0), timeout=3
                )
                _require(
                    getattr(reply, "is_success", False) is True,
                    arm + " reset gripper close rejected",
                )
            time.sleep(0.35)
            q, grips, raw = self._read_state()
        jaws_closed = all(float(value) < 0.35 for value in grips)
        return {
            "outcome": (
                "home"
                if float(np.max(np.abs(q[:12]))) < 0.06
                and abs(float(raw.get("head_pitch_joint", 0.0)) - 0.179474) < 0.003
                and lift_ok
                and jaws_closed
                else "home_unsettled"
            ),
            "state": self.state_payload(q, grips, raw),
        }

    def execute(self, command):
        _require(isinstance(command, dict), "command must be a JSON object")
        kind = command.get("kind") or command.get("op")
        ident = "cmd-" + uuid.uuid4().hex[:12]
        started = time.monotonic()
        with self._op_lock:
            self.stop_event.clear()
            self.busy = True
            self._journal("begin", id=ident, kind=kind)
            result = {"ok": False, "id": ident, "kind": kind}
            try:
                _require(not self.closed, "service is closed")
                if kind in ("trajectory", "segment", "paired", "home_exit", "grip"):
                    self._ensure_control()
                if kind == "trajectory":
                    result.update(self._execute_trajectory(command))
                elif kind == "segment":
                    result.update(self._execute_segment(command))
                elif kind == "paired":
                    result.update(self._execute_paired(command))
                elif kind == "home_exit":
                    side = command.get("side")
                    _require(side in ACTIVE, "side must be left, right or both")
                    q, grips, raw = self._read_state()
                    incoming = self._home_exit_samples(q, side)
                    normalized = {
                        "kind": "trajectory",
                        "side": side,
                        "samples": incoming.tolist(),
                        "period_s": float(command.get("period_s", DEFAULT_PERIOD)),
                        "accuracy_rad": float(command.get("accuracy_rad", 0.010)),
                    }
                    plan = self._prepare_path(normalized, q, grips)
                    plan["settle_s"] = max(0.04, min(0.5, float(command.get("settle_s", DEFAULT_SETTLE))))
                    result.update(self._run_planned(plan, (q, grips, raw)))
                elif kind == "grip":
                    result.update(self._execute_grip(command))
                elif kind == "home":
                    result.update(self._execute_home())
                else:
                    raise LeanError("unknown command kind: " + str(kind))
                result["ok"] = True
            except Exception as exc:
                self.control_ready = False
                result["error"] = str(exc)
                result["stopped"] = self.stop_event.is_set()
                try:
                    q, grips, raw = self._read_state()
                    result["state_after_error"] = self.state_payload(q, grips, raw)
                except Exception as read_error:
                    result["state_error"] = str(read_error)
            finally:
                result["elapsed_s"] = round(time.monotonic() - started, 3)
                result["session"] = self.session
                self.busy = False
                self._journal(
                    "end", id=ident, kind=kind, ok=result["ok"],
                    error=result.get("error"), elapsed_s=result["elapsed_s"],
                    outcome=result.get("outcome"), residual_rad=result.get("residual_rad"),
                )
            return result

    def stop(self):
        self.stop_event.set()
        return {"ok": True, "stop_requested": True, "busy": self.busy}

    def close(self):
        self.stop_event.set()
        with self._op_lock:
            if not self.closed:
                self.closed = True
                if self.take is not None:
                    try:
                        self.recording_report = self.take.finish()
                    except Exception as exc:
                        self.recording_report = {"complete": False, "error": str(exc)}
                    self._journal("service_finish", recording=self.recording_report)
            return {"ok": True, "recording": getattr(self, "recording_report", self.recording_summary())}


class LeanHttpServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, robot):
        super().__init__(address, LeanHandler)
        self.robot = robot


class LeanHandler(BaseHTTPRequestHandler):
    server_version = "sdk65-lean/1"

    def log_message(self, *args):
        return

    def _json(self, payload, status=200):
        raw = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode("utf8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Connection", "close")
        self.end_headers()
        self.wfile.write(raw)

    def _body(self):
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0:
            return {}
        if length > 2_000_000:
            raise LeanError("request body too large")
        value = json.loads(self.rfile.read(length))
        _require(isinstance(value, dict), "JSON object required")
        return value

    def do_GET(self):
        robot = self.server.robot
        if self.path in ("/", "/status", "/health"):
            self._json(robot.status())
        else:
            self._json({"ok": False, "error": "not found"}, 404)

    def do_POST(self):
        robot = self.server.robot
        try:
            if self.path == "/record":
                self._json(robot.start_recording())
            elif self.path == "/stop":
                self._json(robot.stop())
            elif self.path == "/finish":
                self._json(robot.close())
            elif self.path == "/observe":
                body = self._body()
                result = robot.observe(
                    views=body.get("views"),
                    include_images=bool(body.get("include_images", False)),
                )
                self._json(result)
            elif self.path == "/execute":
                result = robot.execute(self._body())
                self._json(result)
            else:
                self._json({"ok": False, "error": "not found"}, 404)
        except Exception as exc:
            self._json({"ok": False, "error": str(exc)}, 400)


def make_server(robot, host="127.0.0.1", port=8770):
    return LeanHttpServer((host, int(port)), robot)


def serve(host="127.0.0.1", port=8770, take=None, defer_record=False):
    os.umask(0o077)
    with locked(ROOT):
        owner = exclusive_start()
        robot = LeanRobot(owner, root=ROOT, take_name=take, auto_record=not defer_record)
        robot._started = time.monotonic()
        server = make_server(robot, host, port)
        previous = signal.getsignal(signal.SIGTERM)

        def shutdown_handler(*_):
            robot.stop()
            threading.Thread(target=server.shutdown, daemon=True).start()

        signal.signal(signal.SIGTERM, shutdown_handler)
        print(
            f"LEAN_READY http://{host}:{port} session={owner.session} "
            f"recording={robot.recording_summary().get('healthy')}",
            flush=True,
        )
        try:
            server.serve_forever(poll_interval=0.2)
        finally:
            signal.signal(signal.SIGTERM, previous)
            robot.close()
            server.server_close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="65号 EX001 精简阶段式 SDK 服务")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8770)
    parser.add_argument("--take", default=None)
    parser.add_argument("--defer-record", action="store_true")
    args = parser.parse_args()
    serve(args.host, args.port, args.take, args.defer_record)


def call(*args, **kwargs):
    """Enter through an explicitly configured local platform adapter."""
    raise RuntimeError("Configure the local device identity and approved platform adapter before calling this package")
