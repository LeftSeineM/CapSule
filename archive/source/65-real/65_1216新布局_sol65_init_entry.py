"""Audited one-shot EX001 #65 initialization entry with local evidence package."""
from __future__ import annotations

import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import importlib.metadata
import json
import math
from pathlib import Path
import re
import shutil
import socket
import subprocess
import sys
import time
import uuid

import init65


EXPECTED_HOSTNAME = "CONFIGURE_DEVICE_HOST"
EXPECTED_BOOT_ID = "a01de810-3554-4395-b596-dc81cd2ed8ee"
SERIAL = init65.SERIAL
SDK_URI = "x2://127.0.0.1:50051"
SDK_MODEL = "quanta_x1"
PEER_FILTER = "( sport = :50051 or dport = :50051 )"
CONTROL_WRITE_METHODS = (
    ("system", "set_work_mode"),
    ("robot_control", "homing"),
    ("robot_control", "set_manipulator_control_mode"),
    ("head", "set_pose"),
    ("lift", "set_lift_position"),
)
REQUIRED_READ_METHODS = (
    ("system", "get_static_info"),
    ("state", "get_all_joint_states"),
    ("lift", "get_lift_position"),
    ("head_camera", "get_rgb_image"),
    ("head_camera", "get_depth_image"),
    ("left_arm_camera", "get_raw_image"),
    ("right_arm_camera", "get_raw_image"),
)
CAMERA_GETTERS = (
    ("head", "head_camera", "get_rgb_image", ".jpg"),
    ("depth", "head_camera", "get_depth_image", ".bin"),
    ("left", "left_arm_camera", "get_raw_image", ".jpg"),
    ("right", "right_arm_camera", "get_raw_image", ".jpg"),
)


class EntryBlocked(RuntimeError):
    pass


def _utc_now():
    return datetime.now(timezone.utc).isoformat()


def _sha256_file(path: Path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _write_json(path: Path, value):
    path.write_text(
        json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )


def verify_host_identity():
    hostname = socket.gethostname()
    if hostname != EXPECTED_HOSTNAME:
        raise EntryBlocked(f"wrong host: {hostname!r}")
    boot_path = Path("/proc/sys/kernel/random/boot_id")
    boot_id = boot_path.read_text(encoding="utf-8").strip()
    if boot_id != EXPECTED_BOOT_ID:
        raise EntryBlocked(f"boot changed: {boot_id!r}")
    return {"hostname": hostname, "boot_id": boot_id}


def inspect_sdk_occupancy():
    peers = subprocess.check_output(
        ["ss", "-Htn", "state", "established", PEER_FILTER],
        text=True,
        timeout=2,
    )
    listeners = subprocess.check_output(
        ["ss", "-Hltn", "sport = :8770"],
        text=True,
        timeout=2,
    )
    return {"peers": peers.strip(), "port_8770_listeners": listeners.strip()}


def assert_sdk_unoccupied(occupancy):
    if occupancy["peers"]:
        raise EntryBlocked("another SDK connection is established on 50051")
    if occupancy["port_8770_listeners"]:
        raise EntryBlocked("sdk65-lean or another owner is listening on 8770")


def acquire_owner_lock():
    import fcntl

    lock_path = Path.home() / "cap_runs" / ".sdk65" / "owner.lock"
    lock_path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    stream = lock_path.open("a", encoding="utf-8")
    try:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except Exception:
        stream.close()
        raise EntryBlocked("exclusive owner lock unavailable") from None
    return stream


def release_owner_lock(stream):
    if stream is None:
        return
    import fcntl

    try:
        fcntl.flock(stream, fcntl.LOCK_UN)
    finally:
        stream.close()


class ReceiptLog:
    def __init__(self, path: Path):
        self.path = path
        self.stream = path.open("x", encoding="utf-8", buffering=1)
        self.started_monotonic = time.monotonic()
        self.closed = False

    def __call__(self, event, **fields):
        if self.closed:
            raise RuntimeError("receipt log already closed")
        row = {
            "event": event,
            "wall": time.time(),
            "elapsed_s": round(time.monotonic() - self.started_monotonic, 6),
            **fields,
        }
        line = json.dumps(row, ensure_ascii=False, allow_nan=False)
        self.stream.write(line + "\n")
        self.stream.flush()
        print("NOTE " + line, flush=True)

    def close(self):
        if not self.closed:
            self.stream.flush()
            self.stream.close()
            self.closed = True


def start_passive_health(package_root: Path):
    import health

    script = Path(__file__).with_name("passive_monitor.py").read_text(
        encoding="utf-8"
    )
    monitor = health.Health(script, package_root / "passive.jsonl")
    values = monitor.ready()
    return monitor, values


def stop_passive_health(monitor):
    if monitor is None:
        return
    process = monitor.process
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=3)
    monitor.thread.join(timeout=3)


def _rpc_seconds(diagnostics, name):
    times = diagnostics.get("rpc_times", {}).get(name)
    if isinstance(times, list) and len(times) == 2:
        return round(float(times[1]) - float(times[0]), 6)
    return None


def structured_native_diagnostics(diagnostics):
    head_response = diagnostics.get("head")
    head_entry = {
        "outcome": "success" if head_response is not None else "error",
        "rpc_s": _rpc_seconds(diagnostics, "head"),
        "response": head_response,
    }
    arm_entries = {}
    for side in ("left", "right"):
        response = diagnostics.get(side)
        error = diagnostics.get(side + "_error")
        if response is not None and error is None:
            arm_entries[side] = {
                "outcome": "success",
                "rpc_s": _rpc_seconds(diagnostics, side),
                "response": response,
            }
        else:
            is_timeout = "DEADLINE_EXCEEDED" in str(error) or "Deadline Exceeded" in str(error)
            arm_entries[side] = {
                "outcome": "timeout" if is_timeout else "error",
                "rpc_s": _rpc_seconds(diagnostics, side),
                "error": str(error)[:1200],
                "inference": (
                    "native call timed out; no thermal or health conclusion inferred"
                    if is_timeout
                    else "native call failed; no health conclusion inferred"
                ),
            }
    mode_response = diagnostics.get("mode")
    mode_error = diagnostics.get("mode_error")
    if mode_response is not None and mode_error is None:
        mode_entry = {
            "outcome": "success",
            "rpc_s": _rpc_seconds(diagnostics, "mode"),
            "response": mode_response,
        }
    else:
        mode_entry = {
            "outcome": "unavailable",
            "rpc_s": _rpc_seconds(diagnostics, "mode"),
            "error": str(mode_error)[:1200],
            "note": "read-only getter before SDK mode switch",
        }
    return {
        "sdk_version": diagnostics.get("sdk_version"),
        "head_motor_status": head_entry,
        "left_arm_motor_status": arm_entries["left"],
        "right_arm_motor_status": arm_entries["right"],
        "dynamic_info": {
            "outcome": "success" if diagnostics.get("dynamic") is not None else "error",
            "rpc_s": _rpc_seconds(diagnostics, "dynamic"),
            "response": diagnostics.get("dynamic"),
        },
        "manipulator_mode_getter": mode_entry,
        "left_arm_public_getters": diagnostics.get("methods", []),
        "joint_fields": diagnostics.get("joint_fields", {}),
        "joint_names": diagnostics.get("effort_names", []),
        "client_cleanup_methods": diagnostics.get("client_cleanup", []),
        "critical_notice": (
            "Native left/right motor_status timeouts are listed separately and are not "
            "interpreted as thermal or health results."
        ),
    }


def inspect_client_surface(client):
    read_methods = {}
    write_methods = {}
    for owner_name, method_name in REQUIRED_READ_METHODS:
        owner = getattr(client, owner_name, None)
        read_methods[f"{owner_name}.{method_name}"] = callable(
            getattr(owner, method_name, None)
        )
    for owner_name, method_name in CONTROL_WRITE_METHODS:
        owner = getattr(client, owner_name, None)
        write_methods[f"{owner_name}.{method_name}"] = callable(
            getattr(owner, method_name, None)
        )
    return {
        "read_methods_present": read_methods,
        "control_methods_present_not_invoked": write_methods,
        "control_methods_invoked_by_preflight": [],
        "client_types": {
            name: type(getattr(client, name, None)).__name__
            for name in (
                "system",
                "robot_control",
                "state",
                "lift",
                "head",
                "head_camera",
                "left_arm_camera",
                "right_arm_camera",
            )
        },
    }


def probe_state_stability(client):
    first = init65.read_state(client)
    time.sleep(init65.START_STABILITY_GAP_S)
    second = init65.read_state(client)
    arm_delta = init65._max_delta(first.arms, second.arms)
    lift_delta = abs(first.lift_m - second.lift_m)
    head_delta = max(
        abs(first.head_pitch_rad - second.head_pitch_rad),
        abs(first.head_yaw_rad - second.head_yaw_rad),
    )
    grip_delta = init65._max_delta(first.grips, second.grips)
    stability = {
        "sample_gap_s": init65.START_STABILITY_GAP_S,
        "max_arm_delta_rad": arm_delta,
        "lift_delta_m": lift_delta,
        "head_delta_rad": head_delta,
        "grip_delta_rad": grip_delta,
    }
    if arm_delta >= init65.START_ARM_STABILITY_RAD:
        raise EntryBlocked(f"arms moving at start: {arm_delta:.6f} rad")
    if lift_delta >= init65.START_LIFT_STABILITY_M:
        raise EntryBlocked(f"lift moving at start: {lift_delta:.6f} m")
    if head_delta >= init65.START_HEAD_STABILITY_RAD:
        raise EntryBlocked(f"head moving at start: {head_delta:.6f} rad")
    if grip_delta >= init65.START_GRIP_STABILITY_RAD:
        raise EntryBlocked(f"grippers moving at start: {grip_delta:.6f} rad")
    if abs(second.lift_m - init65.START_LIFT_M) >= init65.START_LIFT_TOL_M:
        raise EntryBlocked(f"startup lift outside reviewed band: {second.lift_m:.6f} m")
    if max(abs(value) for value in second.arms) >= init65.START_MAX_ARM_RAD:
        raise EntryBlocked("startup arm posture outside reviewed band")
    if not init65._jaws_empty(second):
        raise EntryBlocked(f"grippers are not closed/empty at start: {list(second.grips)}")
    return first, second, stability


def capture_frames(client, package_root: Path, label: str):
    captured = {}
    for name, service, method, suffix in CAMERA_GETTERS:
        frame = getattr(getattr(client, service), method)(timeout=2)
        data = bytes(frame.data)
        stamp = frame.header.stamp
        stamp_s = stamp.sec + stamp.nanosec * 1e-9
        received_s = time.time()
        age_s = received_s - stamp_s
        if not 0 <= age_s < 0.5:
            raise EntryBlocked(f"stale {name} frame: age {age_s:.6f} s")
        if name == "depth":
            payload_start = data.find(b"\x89PNG\r\n\x1a\n")
            format_ok = 0 <= payload_start <= 64
        else:
            payload_start = 0
            format_ok = (
                data.startswith(b"\xff\xd8")
                and data.rstrip(b"\0").endswith(b"\xff\xd9")
            )
        if not format_ok:
            raise EntryBlocked(f"invalid {name} frame payload")
        filename = f"{label}_{name}{suffix}"
        path = package_root / filename
        path.write_bytes(data)
        digest = hashlib.sha256(data).hexdigest()
        captured[name] = {
            "file": filename,
            "bytes": len(data),
            "sha256": digest,
            "stamp_s": stamp_s,
            "received_s": received_s,
            "age_s": age_s,
            "payload_start": payload_start,
            "format_ok": format_ok,
        }
    return captured


def summarize_passive(path: Path):
    if not path.exists():
        return {"available": False}
    event_counts = Counter()
    topic_counts = Counter()
    robot_states = Counter()
    motor_nonclean = 0
    motor_observations = 0
    application_codes = Counter()
    application_statuses = Counter()
    temps = {}
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        if not raw_line.strip():
            continue
        try:
            row = json.loads(raw_line)
        except json.JSONDecodeError:
            continue
        event = row.get("event")
        event_counts[event] += 1
        if event != "sample":
            continue
        topic = row.get("topic")
        topic_counts[topic] += 1
        message = row.get("message", {})
        if topic == "/robot_state":
            robot_states[(
                str(message.get("robot_state")),
                str(message.get("error_msg")),
                str(message.get("current_control_mode")),
            )] += 1
        elif topic == "/application/status_code":
            application_statuses[(
                str(message.get("domain")),
                str(message.get("unit")),
                str(message.get("state_code")),
                str(message.get("error_code")),
            )] += 1
        elif topic == "/application/error_codes":
            for item in message.get("error_codes", []):
                application_codes[(
                    str(item.get("error_code")),
                    str(item.get("level")),
                    str(item.get("exception")),
                )] += 1
        elif topic == "/diagnostics":
            for item in message.get("status", []):
                if not str(item.get("name", "")).endswith(": Motor Status"):
                    continue
                motor_observations += 1
                values = {entry["key"]: entry["value"] for entry in item.get("values", [])}
                codes = [
                    int(value)
                    for key, value in values.items()
                    if key.endswith("_error_code")
                ]
                if (
                    any(codes)
                    or int(values.get("Error Count", 1))
                    or int(values.get("Warning Count", 1))
                ):
                    motor_nonclean += 1
                for key, value in values.items():
                    if key.endswith("_temp"):
                        try:
                            numeric = float(value)
                        except (TypeError, ValueError):
                            continue
                        if math.isfinite(numeric):
                            temps.setdefault(key, []).append(numeric)
    return {
        "available": True,
        "event_counts": dict(event_counts),
        "topic_counts": {str(key): value for key, value in topic_counts.items()},
        "robot_state_triples": [
            {"robot_state": key[0], "error_msg": key[1], "current_control_mode": key[2], "count": count}
            for key, count in robot_states.items()
        ],
        "application_status_tuples": [
            {
                "domain": key[0],
                "unit": key[1],
                "state_code": key[2],
                "error_codes": key[3],
                "count": count,
            }
            for key, count in application_statuses.items()
        ],
        "application_error_codes": [
            {"code": key[0], "level": key[1], "exception": key[2], "count": count}
            for key, count in application_codes.items()
        ],
        "passive_motor_status_observations": motor_observations,
        "passive_motor_nonclean_observations": motor_nonclean,
        "passive_motor_temperature_c": {
            key: {"min": min(values), "max": max(values), "count": len(values)}
            for key, values in sorted(temps.items())
        },
        "scope": (
            "Passive ROS diagnostic veto monitor only. It sends no control and is not "
            "presented as a substitute for native SDK motor_status results."
        ),
    }


def write_manifest(package_root: Path, metadata):
    files = {}
    for path in sorted(package_root.iterdir()):
        if not path.is_file() or path.name == "manifest.json":
            continue
        files[path.name] = {
            "bytes": path.stat().st_size,
            "sha256": _sha256_file(path),
        }
    manifest = {
        "generated_utc": _utc_now(),
        **metadata,
        "files": files,
    }
    _write_json(package_root / "manifest.json", manifest)
    return manifest


def _short_recording_status(take):
    status = take.status()
    return {
        "healthy": status.get("healthy"),
        "started": status.get("started"),
        "root": status.get("root"),
        "frames": status.get("frames"),
        "errors": status.get("errors"),
    }


def run_entry(mode: str, run_id: str):
    lock_stream = None
    robot = None
    take = None
    monitor = None
    receipts = None
    package_root = None
    session = uuid.uuid4().hex
    started_wall = time.time()
    result = {}
    exit_code = 0
    try:
        host_identity = verify_host_identity()
        occupancy_before = inspect_sdk_occupancy()
        assert_sdk_unoccupied(occupancy_before)
        lock_stream = acquire_owner_lock()
        occupancy_after_lock = inspect_sdk_occupancy()
        assert_sdk_unoccupied(occupancy_after_lock)

        import x2robot

        robot = x2robot.connect(SDK_URI, model=SDK_MODEL)
        static_info = robot.system.get_static_info(timeout=3)
        if getattr(static_info, "device_sn", None) != SERIAL:
            raise EntryBlocked(f"wrong serial: {getattr(static_info, 'device_sn', None)!r}")

        import film_readonly as recording_module

        recording_module.Path = Path
        recording_module.hashlib = hashlib
        recording_module.json = json
        recording_module.serial = SERIAL
        recording_module.time = time
        take = recording_module.Film(robot, session)
        package_root = Path(take.root)
        receipts = ReceiptLog(package_root / "setup.jsonl")
        try:
            sdk_version = importlib.metadata.version("x2robot")
        except importlib.metadata.PackageNotFoundError:
            sdk_version = None
        entry_metadata = {
            "run_id": run_id,
            "mode": mode,
            "session": session,
            "serial": SERIAL,
            "sdk_version": sdk_version,
            "started_utc": datetime.fromtimestamp(started_wall, timezone.utc).isoformat(),
            "host": host_identity,
            "occupancy_before": occupancy_before,
            "occupancy_after_lock": occupancy_after_lock,
            "package_root": str(package_root),
        }
        receipts("entry_start", **entry_metadata)
        take_status = _short_recording_status(take)
        if take_status["healthy"] is not True:
            raise EntryBlocked("three-view recording not healthy after start")
        receipts("recording_started", **take_status)

        monitor, passive_values = start_passive_health(package_root)
        receipts(
            "passive_veto_ready",
            temperature_c=passive_values,
            scope="read-only veto monitor",
        )

        full_take_status = take.status()
        native_diagnostics = structured_native_diagnostics(
            full_take_status.get("diagnostics", {})
        )
        client_surface = inspect_client_surface(robot)
        first_state, second_state, stability = probe_state_stability(robot)
        monitor.check()
        receipts(
            "sdk_state_verified",
            first=init65._state_payload(first_state),
            second=init65._state_payload(second_state),
            stability=stability,
            native_diagnostics=native_diagnostics,
            client_surface=client_surface,
        )

        before_frames = capture_frames(robot, package_root, "before")
        receipts("frames_captured", label="before", frames=before_frames)
        monitor.check()
        status_before = _short_recording_status(take)

        initialization = None
        after_frames = None
        if mode == "preflight":
            time.sleep(1.2)
            monitor.check()
            status_after = _short_recording_status(take)
            if status_after["healthy"] is not True:
                raise EntryBlocked("recording unhealthy during preflight")
            for camera in ("head", "left", "right"):
                if status_after["frames"][camera] <= status_before["frames"][camera]:
                    raise EntryBlocked(f"{camera} recording frame count did not increase")
            after_frames = capture_frames(robot, package_root, "preflight_after")
            receipts(
                "frames_captured",
                label="preflight_after",
                frames=after_frames,
                recording_before=status_before,
                recording_after=status_after,
            )
            receipts("preflight_complete", no_mode_or_motion_write=True)
            status_label = "ready"
        else:
            initialization = init65.initialize(robot, take, receipts, monitor.check)
            monitor.check()
            after_frames = capture_frames(robot, package_root, "after_init")
            status_after = _short_recording_status(take)
            if status_after["healthy"] is not True:
                raise EntryBlocked("recording unhealthy after initialization")
            for camera in ("head", "left", "right"):
                if status_after["frames"][camera] <= status_before["frames"][camera]:
                    raise EntryBlocked(f"{camera} recording frame count did not increase")
            receipts(
                "frames_captured",
                label="after_init",
                frames=after_frames,
                recording_before=status_before,
                recording_after=status_after,
            )
            receipts("initialize_complete", initialization=initialization)
            status_label = "initialized"

        final_passive_values = monitor.check()
        final_take_status = _short_recording_status(take)
        receipts(
            "recording_seal_request",
            take_status=final_take_status,
            passive_temperature_c=final_passive_values,
        )
        stop_passive_health(monitor)
        monitor = None
        receipts.close()
        receipts = None
        try:
            recording_report = take.finish()
        finally:
            take = None
        passive_summary = summarize_passive(package_root / "passive.jsonl")
        result = {
            "status": status_label,
            **entry_metadata,
            "completed_utc": _utc_now(),
            "elapsed_s": round(time.time() - started_wall, 6),
            "serial_readback": static_info.device_sn,
            "initial_state": init65._state_payload(first_state),
            "second_state": init65._state_payload(second_state),
            "stability": stability,
            "native_diagnostics": native_diagnostics,
            "client_surface": client_surface,
            "frames": {"before": before_frames, "after": after_frames},
            "initialization": initialization,
            "recording": recording_report,
            "passive_veto": passive_summary,
            "control_writes_sent_by_preflight": [],
        }
        _write_json(package_root / "result.json", result)
        manifest = write_manifest(
            package_root,
            {
                "run_id": run_id,
                "mode": mode,
                "session": session,
                "serial": SERIAL,
                "status": status_label,
            },
        )
        print("SOL65_PACKAGE " + str(package_root), flush=True)
        print(
            "SOL65_RESULT "
            + json.dumps({
                "status": status_label,
                "mode": mode,
                "session": session,
                "files": len(manifest["files"]),
                "recording_frames": recording_report.get("frames"),
                "recording_errors": recording_report.get("errors"),
            }, ensure_ascii=False),
            flush=True,
        )
    except Exception as exc:
        exit_code = 1
        if receipts is not None:
            try:
                receipts(
                    "blocked",
                    error_type=type(exc).__name__,
                    reason=str(exc)[:1000],
                    no_retry=True,
                )
            except Exception:
                pass
        stop_passive_health(monitor)
        monitor = None
        if receipts is not None:
            try:
                receipts.close()
            except Exception:
                pass
            receipts = None
        recording_report = None
        if take is not None:
            try:
                recording_report = take.finish()
            except Exception as finish_exc:
                print(f"recording finish error: {finish_exc}", file=sys.stderr, flush=True)
            take = None
        if package_root is not None and package_root.exists():
            passive_summary = summarize_passive(package_root / "passive.jsonl")
            result = {
                "status": "blocked",
                "mode": mode,
                "run_id": run_id,
                "session": session,
                "serial": SERIAL,
                "completed_utc": _utc_now(),
                "elapsed_s": round(time.time() - started_wall, 6),
                "error_type": type(exc).__name__,
                "reason": str(exc)[:1000],
                "no_retry": True,
                "recording": recording_report,
                "passive_veto": passive_summary,
            }
            try:
                _write_json(package_root / "result.json", result)
                manifest = write_manifest(
                    package_root,
                    {
                        "run_id": run_id,
                        "mode": mode,
                        "session": session,
                        "serial": SERIAL,
                        "status": "blocked",
                    },
                )
                print("SOL65_PACKAGE " + str(package_root), flush=True)
                print(
                    "SOL65_RESULT "
                    + json.dumps({
                        "status": "blocked",
                        "mode": mode,
                        "session": session,
                        "files": len(manifest["files"]),
                    }, ensure_ascii=False),
                    flush=True,
                )
            except Exception as manifest_exc:
                print(f"blocked package error: {manifest_exc}", file=sys.stderr, flush=True)
        print(
            json.dumps({
                "status": "blocked",
                "error_type": type(exc).__name__,
                "reason": str(exc)[:1000],
            }, ensure_ascii=False),
            file=sys.stderr,
            flush=True,
        )
    finally:
        stop_passive_health(monitor)
        if receipts is not None:
            try:
                receipts.close()
            except Exception:
                pass
        if take is not None:
            try:
                take.finish()
            except Exception:
                pass
        if robot is not None:
            close = getattr(robot, "close", None) or getattr(robot, "disconnect", None)
            if callable(close):
                try:
                    close()
                except Exception:
                    pass
        release_owner_lock(lock_stream)
    return exit_code


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--mode",
        choices=("preflight", "initialize"),
        default="initialize",
        help="preflight is read-only; initialize performs the audited one-shot motion sequence",
    )
    parser.add_argument(
        "--run-id",
        default=datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "-" + uuid.uuid4().hex[:8],
    )
    args = parser.parse_args(argv)
    if not re.fullmatch(r"[0-9A-Za-z_-]{1,80}", args.run_id):
        parser.error("invalid run-id")
    return run_entry(args.mode, args.run_id)


if __name__ == "__main__":
    raise SystemExit(main())
