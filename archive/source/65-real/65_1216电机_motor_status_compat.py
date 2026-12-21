"""Read-only, dependency-free helpers for EX001 motor-status diagnosis.

This module never opens a connection, constructs a vendor client, sends a
command, changes a controller mode, or requests recovery.  A caller may pass
an already-authorized SDK client to ``read_motor_status_compat``.  The only
SDK methods touched by that function are:

* ``<device>.get_motor_status``
* ``state.get_all_joint_states`` as an explicitly degraded telemetry fallback

Missing SDK motor status is never converted into a healthy result.  Passive
ROS evidence is parsed separately and cannot authorize motion.
"""
from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import asdict, is_dataclass
import json
import math
from pathlib import Path
import re
import time

SCHEMA_SDK = "xr65.motor_readonly.v1"
SCHEMA_PASSIVE = "xr65.passive_diagnostics.v1"
MOTOR_DEVICES = ("left_arm", "right_arm", "left_gripper", "right_gripper", "lift")
ARM_STATUS_TOPICS = {
    "left_arm": "/left_arm/joint_motor_status",
    "right_arm": "/right_arm/joint_motor_status",
}
REQUIRED_GRIPPER_STATUS_TOPICS = {
    "left_gripper": "/gripper/gripper_motor_status/left",
    "right_gripper": "/gripper/gripper_motor_status/right",
}


def _error_info(exc):
    code_obj = None
    code_fn = getattr(exc, "code", None)
    if callable(code_fn):
        try:
            code_obj = code_fn()
        except Exception:
            code_obj = None
    code = getattr(code_obj, "name", None)
    if code is None and code_obj is not None:
        code = str(code_obj)
    if code is None:
        match = re.search(r"StatusCode\.([A-Z_]+)", str(exc))
        code = match.group(1) if match else "ERROR"
    code = str(code).replace("StatusCode.", "").strip()
    details = None
    details_fn = getattr(exc, "details", None)
    if callable(details_fn):
        try:
            details = details_fn()
        except Exception:
            details = None
    if details is None:
        match = re.search(r'details\s*=\s*"([^"]*)"', str(exc))
        details = match.group(1) if match else ""
    return {
        "code": code,
        "details": str(details)[:240],
        "exception_type": type(exc).__name__,
    }


def _is_deadline_exceeded(exc):
    info = _error_info(exc)
    return info["code"] == "DEADLINE_EXCEEDED" or "DEADLINE_EXCEEDED" in str(exc)


def _normalize_reply(reply):
    if hasattr(reply, "to_dict"):
        try:
            return reply.to_dict()
        except Exception:
            pass
    if is_dataclass(reply):
        return asdict(reply)
    for key in ("model_dump", "dict"):
        fn = getattr(reply, key, None)
        if callable(fn):
            try:
                return fn()
            except Exception:
                pass
    raise TypeError("unsupported SDK reply type: " + type(reply).__name__)


def _reported_healthy(data):
    if not isinstance(data, dict):
        return None
    for key in ("allJointsHealthy", "all_joints_healthy"):
        if key in data:
            return data[key] is True
    return None


def _read_native_motor_status(client, device, timeout):
    started = time.monotonic()
    try:
        fn = getattr(getattr(client, device), "get_motor_status")
        reply = fn(timeout=timeout)
    except Exception as exc:
        elapsed = round((time.monotonic() - started) * 1000.0, 3)
        info = _error_info(exc)
        return {
            "available": False,
            "deadline_exceeded": _is_deadline_exceeded(exc),
            "code": info["code"],
            "details": info["details"],
            "exception_type": info["exception_type"],
            "elapsed_ms": elapsed,
            "reports_all_joints_healthy": None,
            "data": None,
        }
    elapsed = round((time.monotonic() - started) * 1000.0, 3)
    data = _normalize_reply(reply)
    return {
        "available": True,
        "deadline_exceeded": False,
        "code": "OK",
        "details": "",
        "exception_type": None,
        "elapsed_ms": elapsed,
        "reports_all_joints_healthy": _reported_healthy(data),
        "data": data,
    }


def _read_native_joint_state(client, timeout):
    started = time.monotonic()
    try:
        reply = client.state.get_all_joint_states(timeout=timeout)
        names = list(reply.name)
        position = [float(value) for value in reply.position]
        velocity = [float(value) for value in reply.velocity]
        effort = [float(value) for value in reply.effort]
        lengths = {len(names), len(position), len(velocity), len(effort)}
        if len(lengths) != 1 or not names:
            raise ValueError("inconsistent native joint-state field lengths")
        if not all(math.isfinite(value) for value in (*position, *velocity, *effort)):
            raise ValueError("non-finite native joint-state value")
        return {
            "available": True,
            "source": "state.get_all_joint_states",
            "elapsed_ms": round((time.monotonic() - started) * 1000.0, 3),
            "names": names,
            "position": position,
            "velocity": velocity,
            "effort": effort,
            "note": "raw joint telemetry only; effort is not a motor error status",
        }
    except Exception as exc:
        info = _error_info(exc)
        return {
            "available": False,
            "source": "state.get_all_joint_states",
            "elapsed_ms": round((time.monotonic() - started) * 1000.0, 3),
            "code": info["code"],
            "details": info["details"] or str(exc)[:240],
            "exception_type": info["exception_type"],
        }


def read_motor_status_compat(client, *, timeout=1.5, devices=MOTOR_DEVICES):
    """Attempt native motor status once per device, then fall back honestly.

    ``timeout`` is passed unchanged to every read-only RPC.  There is no retry
    loop.  A native DEADLINE_EXCEEDED is retained as an explicit unavailable
    result.  Native joint states may then be returned as degraded telemetry,
    but they never set ``motor_health_verified`` or authorize execution.
    """
    if not isinstance(timeout, (int, float)) or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("timeout must be a finite positive number")
    unknown = [name for name in devices if name not in MOTOR_DEVICES]
    if unknown:
        raise ValueError("unsupported read-only device: " + ",".join(unknown))
    native = {}
    for device in devices:
        native[device] = _read_native_motor_status(client, device, float(timeout))
    needs_joint_fallback = any(not item["available"] for item in native.values())
    joint_state = None
    if needs_joint_fallback:
        joint_state = _read_native_joint_state(client, float(timeout))
    verified = all(
        item["available"] and item["reports_all_joints_healthy"] is True
        for item in native.values()
    ) and bool(native)
    return {
        "schema": SCHEMA_SDK,
        "read_only": True,
        "timeout_s": float(timeout),
        "retry_count": 0,
        "native_motor_status": native,
        "native_motor_status_complete": all(item["available"] for item in native.values()),
        "motor_health_verified": verified,
        "degraded_joint_telemetry": joint_state,
        "fallback_semantics": "telemetry_only_not_motor_health",
        "controller_changes": [],
        "recovery_attempted": False,
        "execution_authorized": False,
    }


def _load_json_or_object(value):
    if isinstance(value, (str, Path)):
        return json.loads(Path(value).read_bytes())
    return value


def summarize_sdk_status(value):
    """Normalize a saved sdk65 status JSON without contacting its service."""
    document = _load_json_or_object(value)
    recording = document.get("recording") or {}
    diagnostics = recording.get("diagnostics") or {}
    rpc_times = diagnostics.get("rpc_times") or {}
    measured = {}
    for name, pair in rpc_times.items():
        if isinstance(pair, list) and len(pair) == 2 and all(isinstance(x, (int, float)) for x in pair):
            measured[name] = round((pair[1] - pair[0]) * 1000.0, 3)
    arms = {}
    aliases = {"left_arm": ("left", "left_error"), "right_arm": ("right", "right_error")}
    for arm, (ok_key, error_key) in aliases.items():
        error_text = diagnostics.get(error_key)
        native_text = diagnostics.get(ok_key)
        entry = {"rpc_elapsed_ms": measured.get(ok_key.replace("_error", ""))}
        if error_text:
            error_name = "DEADLINE_EXCEEDED" if "DEADLINE_EXCEEDED" in str(error_text) else "ERROR"
            match = re.search(r'details\s*=\s*"([^"]*)"', str(error_text))
            entry.update(
                sdk_rpc="unavailable",
                code=error_name,
                details=match.group(1) if match else str(error_text)[:240],
                raw_native_reply=None,
            )
        elif native_text:
            entry.update(
                sdk_rpc="reply",
                code="OK",
                details="",
                raw_native_reply=str(native_text)[:500],
            )
        else:
            entry.update(sdk_rpc="not_sampled", code=None, details="", raw_native_reply=None)
        arms[arm] = entry
    return {
        "service": document.get("service"),
        "serial": document.get("serial"),
        "session": document.get("session"),
        "ok": document.get("ok"),
        "busy": document.get("busy"),
        "closed": document.get("closed"),
        "adapter": document.get("adapter"),
        "recording_healthy": recording.get("healthy"),
        "rpc_elapsed_ms": measured,
        "arms": arms,
        "head_native_reply": diagnostics.get("head"),
        "joint_fields": diagnostics.get("joint_fields"),
        "telemetry_sample_count": len(diagnostics.get("samples") or []),
    }


def _level_number(value):
    if isinstance(value, str) and len(value) == 1:
        return ord(value)
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return int(value)
    return None


def _compact_sources(rows):
    grouped = defaultdict(list)
    for row in rows:
        if row.get("event") != "source":
            continue
        grouped[row.get("topic", "")].append(
            {
                "received_utc": row.get("received_utc"),
                "types": list(row.get("types") or []),
                "publishers": list(row.get("publishers") or []),
                "subscribers": list(row.get("subscribers") or []),
            }
        )
    result = {}
    for topic, observations in grouped.items():
        observations.sort(key=lambda item: item["received_utc"] or "")
        result[topic] = {
            "types": sorted({item for entry in observations for item in entry["types"]}),
            "observations": observations,
            "publisher_sets": [
                sorted(set(item["publishers"])) for item in observations
            ],
            "absent_at_every_observation": all(not item["publishers"] for item in observations),
        }
    return result


def analyze_passive_jsonl(value):
    """Summarize existing passive ROS diagnostics; performs no I/O beyond input."""
    path = Path(value) if isinstance(value, (str, Path)) else None
    lines = path.read_bytes().splitlines() if path is not None else list(value)
    rows = [json.loads(line) for line in lines if line.strip()]
    samples = [row for row in rows if row.get("event") == "sample"]
    sources = _compact_sources(rows)
    discoveries = {
        row.get("topic"): row
        for row in rows
        if row.get("event") == "discovery"
    }
    motor_nodes = {}
    error_records = defaultdict(
        lambda: {"count": 0, "first_utc": None, "last_utc": None}
    )
    status_error_records = defaultdict(
        lambda: {"count": 0, "first_utc": None, "last_utc": None}
    )
    robot_states = defaultdict(lambda: {"count": 0, "first_utc": None, "last_utc": None})
    for row in samples:
        topic = row.get("topic")
        message = row.get("message") or {}
        received = row.get("received_utc")
        if topic == "/diagnostics":
            for status in message.get("status") or []:
                name = status.get("name") or ""
                if not name.endswith(": Motor Status"):
                    continue
                node = name.split(":", 1)[0].strip()
                level = _level_number(status.get("level"))
                values = {
                    item.get("key"): item.get("value")
                    for item in status.get("values") or []
                    if isinstance(item, dict)
                }
                error_values = {
                    key: value for key, value in values.items() if key.endswith("_error_code")
                }
                all_zero = bool(error_values) and all(str(value) == "0" for value in error_values.values())
                reported_normal = (
                    level == 0
                    and status.get("message") == "All motors operating normally"
                    and all_zero
                )
                aggregate = motor_nodes.setdefault(
                    node,
                    {
                        "name": name,
                        "message": status.get("message"),
                        "level": level,
                        "reported_normal_samples": 0,
                        "samples": 0,
                        "error_values": error_values,
                        "first_utc": received,
                        "last_utc": received,
                    },
                )
                aggregate["samples"] += 1
                aggregate["reported_normal_samples"] += int(reported_normal)
                aggregate["last_utc"] = received
                aggregate["error_values"] = error_values
        elif topic == "/application/error_codes":
            for entry in message.get("error_codes") or []:
                frame = (entry.get("header") or {}).get("frame_id", "")
                key = (
                    frame,
                    entry.get("error_code"),
                    entry.get("level"),
                    entry.get("exception", ""),
                )
                aggregate = error_records[key]
                aggregate["count"] += 1
                aggregate["first_utc"] = aggregate["first_utc"] or received
                aggregate["last_utc"] = received
        elif topic == "/application/status_code":
            frame = (message.get("header") or {}).get("frame_id", "")
            for entry in message.get("error_code") or []:
                key = (
                    frame,
                    entry.get("error_code"),
                    entry.get("level"),
                    entry.get("exception", ""),
                )
                aggregate = status_error_records[key]
                aggregate["count"] += 1
                aggregate["first_utc"] = aggregate["first_utc"] or received
                aggregate["last_utc"] = received
        elif topic == "/robot_state":
            key = (
                message.get("robot_state"),
                message.get("current_control_mode"),
                message.get("error_msg") or "",
            )
            aggregate = robot_states[key]
            aggregate["count"] += 1
            aggregate["first_utc"] = aggregate["first_utc"] or received
            aggregate["last_utc"] = received

    application_errors = []
    blocking_by_key = {}
    for (frame, code, level, exception), observed in sorted(
        error_records.items(), key=lambda item: str(item[0])
    ):
        item = {
            "source": "/application/error_codes",
            "frame_id": frame,
            "error_code": code,
            "level": level,
            "exception": exception,
            **observed,
        }
        application_errors.append(item)
        if isinstance(level, (int, float)) and level >= 3:
            blocking_by_key[(frame, code)] = {
                key: value for key, value in item.items() if key != "source"
            }
    status_errors = []
    for (frame, code, level, exception), observed in sorted(
        status_error_records.items(), key=lambda item: str(item[0])
    ):
        item = {
            "source": "/application/status_code",
            "frame_id": frame,
            "inner_error_code": code,
            "level": level,
            "exception": exception,
            **observed,
        }
        status_errors.append(item)
    known_blockers = {
        (item["frame_id"], item["exception"]) for item in blocking_by_key.values()
    }
    for item in status_errors:
        key = (item["frame_id"], item["exception"])
        if (
            isinstance(item["level"], (int, float))
            and item["level"] >= 3
            and item["frame_id"]
            and key not in known_blockers
        ):
            blocking_by_key[(item["frame_id"], item["inner_error_code"])] = {
                "frame_id": item["frame_id"],
                "error_code": item["inner_error_code"],
                "level": item["level"],
                "exception": item["exception"],
                "count": item["count"],
                "first_utc": item["first_utc"],
                "last_utc": item["last_utc"],
            }
    robot_state_entries = []
    for (state, mode, error_msg), observed in robot_states.items():
        robot_state_entries.append(
            {
                "robot_state": state,
                "current_control_mode": mode,
                "error_msg": error_msg,
                **observed,
            }
        )
    blocking_faults = sorted(
        blocking_by_key.values(), key=lambda item: (str(item["frame_id"]), int(item["error_code"] or 0))
    )
    robot_state_blocking = [
        item for item in robot_state_entries if str(item["error_msg"]).strip()
    ]
    arm_interfaces = {}
    for arm, topic in ARM_STATUS_TOPICS.items():
        observation = sources.get(topic)
        publisher_sets = observation["publisher_sets"] if observation else []
        arm_interfaces[arm] = {
            "motor_status_topic": topic,
            "observed": observation is not None,
            "publisher_sets": publisher_sets,
            "no_publisher_at_every_observation": bool(
                observation and observation["absent_at_every_observation"]
            ),
            "vendor_node_diagnostic": motor_nodes.get(arm),
        }
    blocked = bool(blocking_faults or robot_state_blocking)
    return {
        "schema": SCHEMA_PASSIVE,
        "source_rows": len(rows),
        "sample_count": len(samples),
        "arm_interfaces": arm_interfaces,
        "gripper_status_interfaces": {
            name: {
                "topic": topic,
                "publisher_sets": (sources.get(topic) or {}).get("publisher_sets", []),
                "no_publisher_at_every_observation": bool(
                    sources.get(topic, {}).get("absent_at_every_observation")
                ),
            }
            for name, topic in REQUIRED_GRIPPER_STATUS_TOPICS.items()
        },
        "motor_node_diagnostics": motor_nodes,
        "application_errors": application_errors,
        "status_errors": status_errors,
        "robot_states": robot_state_entries,
        "blocking_faults": blocking_faults,
        "robot_state_blocking": robot_state_blocking,
        "diagnostic_publisher_nodes": [
            item.get("node")
            for item in (discoveries.get("/diagnostics") or {}).get("publishers", [])
            if isinstance(item, dict)
        ],
        "execution_gate": "blocked" if blocked else "not_authorized_by_diagnostics",
        "execution_allowed": False,
        "automatic_recovery_allowed": False,
        "recovery_attempted": False,
    }


def diagnose_local_evidence(sdk_status, passive_jsonl):
    """Combine saved SDK and passive evidence without contacting hardware."""
    sdk = summarize_sdk_status(sdk_status)
    passive = analyze_passive_jsonl(passive_jsonl)
    rpc_deadlines = [
        arm for arm, item in sdk["arms"].items() if item.get("code") == "DEADLINE_EXCEEDED"
    ]
    normal_nodes = [
        node for node, item in passive["motor_node_diagnostics"].items()
        if item["samples"] == item["reported_normal_samples"] and item["samples"] > 0
    ]
    blockers = []
    for fault in passive["blocking_faults"]:
        blockers.append(
            f"{fault['frame_id']} {fault['error_code']} {fault['exception']} (level {fault['level']})"
        )
    for state in passive["robot_state_blocking"]:
        blockers.append(f"robot_state={state['robot_state']}: {state['error_msg'].strip()}")
    return {
        "schema": "xr65.motor_diagnosis.v1",
        "sdk_arm_rpc_deadline": rpc_deadlines,
        "arm_status_topics_without_publisher": [
            arm for arm, item in passive["arm_interfaces"].items()
            if item["no_publisher_at_every_observation"]
        ],
        "vendor_nodes_reporting_normal": normal_nodes,
        "distinct_root_causes": {
            "sdk_status_bridge": "Arm/other get_motor_status RPC waits on motor-status topics with no publishers.",
            "separate_protection_faults": blockers,
        },
        "execution_gate": "blocked" if blockers else "not_authorized_by_diagnostics",
        "execution_allowed": False,
        "automatic_recovery_allowed": False,
        "recovery_attempted": False,
        "sdk": sdk,
        "passive": passive,
    }
