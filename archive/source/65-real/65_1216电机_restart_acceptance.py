"""Pure-local acceptance checks for one on-site SDK-service restart.

Nothing here runs Docker, SSH, SDK calls, or recovery.  The on-site owner
supplies normalized before/after observations.  The evaluator fails closed:
it may accept that only the named SDK service instance changed, while the
execution gate stays blocked until faults are explicitly cleared with
separate verified evidence.
"""
from __future__ import annotations

from copy import deepcopy
import math

TARGET_SERVICE = "ex001-sdk_server-1"
EXPECTED_SERIAL = "CONFIGURE_DEVICE_SERIAL"
SCHEMA = "xr65.restart_acceptance.v1"


def _service_view(name, record):
    if not isinstance(record, dict):
        raise ValueError("service record must be an object: " + name)
    if "Id" in record:
        state = record.get("State") or {}
        return {
            "name": str(record.get("Name", name)).lstrip("/"),
            "id": record.get("Id"),
            "started_at": state.get("StartedAt"),
            "running": state.get("Running"),
            "restart_count": record.get("RestartCount"),
        }
    return {
        "name": name.lstrip("/"),
        "id": record.get("id", record.get("instance_id")),
        "started_at": record.get("started_at"),
        "running": record.get("running"),
        "restart_count": record.get("restart_count"),
    }


def _services(snapshot):
    raw = snapshot.get("services")
    if isinstance(raw, list):
        raw = {str(item.get("Name", item.get("name", ""))).lstrip("/"): item for item in raw}
    if not isinstance(raw, dict):
        raise ValueError("snapshot.services must be a mapping or Docker inspect list")
    result = {}
    for name, record in raw.items():
        view = _service_view(str(name).lstrip("/"), record)
        if not view["id"] or not view["started_at"] or not isinstance(view["running"], bool):
            raise ValueError("missing service identity fields for " + str(name))
        result[view["name"]] = view
    return result


def _window_check(snapshot, label):
    window = snapshot.get("window")
    if not isinstance(window, dict):
        return {"clear": False, "label": label, "missing": ["window"]}
    required = {
        "ok": True,
        "busy": False,
        "closed": False,
        "active_request": None,
        "pending": None,
        "requested_work": False,
        "motion_locked": False,
    }
    missing = [key for key in required if key not in window]
    failed = [key for key, value in required.items() if key in window and window[key] is not value]
    return {
        "clear": not missing and not failed,
        "label": label,
        "missing": missing,
        "failed": failed,
    }


def _arm_readback(entry, arms=6):
    if not isinstance(entry, dict):
        return False
    if entry.get("ok") is not True:
        return False
    positions = entry.get("position")
    if not isinstance(positions, list) or len(positions) != arms:
        return False
    return all(
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
        for value in positions
    )


def _readback_check(snapshot, label):
    sdk = snapshot.get("sdk")
    if not isinstance(sdk, dict):
        return {"complete": False, "label": label, "serial_matches": False, "missing": ["sdk"]}
    serial_matches = sdk.get("serial") == EXPECTED_SERIAL
    arms = {
        arm: _arm_readback(sdk.get(arm))
        for arm in ("left_arm", "right_arm")
    }
    return {
        "complete": serial_matches and all(arms.values()),
        "label": label,
        "serial_matches": serial_matches,
        "arms": arms,
    }


def _fault_key(item):
    return (
        str(item.get("frame_id", "")),
        item.get("error_code"),
        str(item.get("exception", "")),
    )


def _fault_set(protection):
    if not isinstance(protection, dict):
        return None
    if "blocking_faults" not in protection:
        return None
    fault_items = protection.get("blocking_faults") or []
    if not isinstance(fault_items, list):
        return None
    result = []
    for item in fault_items:
        if not isinstance(item, dict) or not _fault_key(item)[0] or _fault_key(item)[1] is None:
            return None
        result.append(item)
    for item in protection.get("robot_state_blocking") or []:
        key = str(item.get("error_msg", "")).strip()
        if key:
            result.append(
                {
                    "frame_id": "robot_state",
                    "error_code": item.get("robot_state"),
                    "exception": key,
                }
            )
    return result


def _protection_assessment(before, after):
    before_items = _fault_set(before.get("protection"))
    after_items = _fault_set(after.get("protection"))
    if before_items is None or after_items is None:
        return {
            "explicitly_cleared": False,
            "reason": "before/after protection.blocking_faults must both be explicit",
            "original_faults": [],
            "after_faults": [],
        }
    original_keys = {_fault_key(item) for item in before_items}
    after_keys = {_fault_key(item) for item in after_items}
    recovery = after.get("explicit_recovery")
    if recovery is None and isinstance(after.get("protection"), dict):
        recovery = after["protection"].get("explicit_recovery")
    explicit = False
    reason = "missing explicit_recovery receipt"
    if isinstance(recovery, dict):
        cleared = recovery.get("cleared_fault_keys") or []
        cleared_keys = {tuple(item) if isinstance(item, list) else _fault_key(item) for item in cleared}
        method = str(recovery.get("method", "")).strip().lower()
        if recovery.get("operator_verified") is not True or recovery.get("authorized") is not True:
            reason = "recovery receipt is not operator-verified and authorized"
        elif recovery.get("automatic") is not False or method in ("restart", "auto", "automatic", ""):
            reason = "restart/automatic action cannot count as explicit recovery"
        elif not original_keys <= cleared_keys:
            reason = "explicit recovery does not cover every original protection fault"
        elif after_keys:
            reason = "blocking faults are still present after restart"
        else:
            explicit = True
            reason = "explicit recovery verified; separate runtime preflight still required"
    return {
        "explicitly_cleared": explicit,
        "reason": reason,
        "original_faults": before_items,
        "after_faults": after_items,
    }


def evaluate_restart(before, after):
    """Compare pure snapshots; never performs the restart or recovery itself."""
    before = deepcopy(before)
    after = deepcopy(after)
    checks = {}
    errors = []
    try:
        before_services = _services(before)
        after_services = _services(after)
    except ValueError as exc:
        before_services, after_services = {}, {}
        errors.append(str(exc))
    names_before = set(before_services)
    names_after = set(after_services)
    target_present = TARGET_SERVICE in names_before and TARGET_SERVICE in names_after
    changed = []
    unchanged = []
    other_names = sorted(names_before & names_after - {TARGET_SERVICE})
    if target_present:
        old, new = before_services[TARGET_SERVICE], after_services[TARGET_SERVICE]
        target_changed = old["id"] != new["id"] or old["started_at"] != new["started_at"]
        target_running = old["running"] is True and new["running"] is True
    else:
        target_changed = False
        target_running = False
    if names_before != names_after:
        changed.extend(sorted(names_before ^ names_after))
    for name in sorted(names_before & names_after):
        old, new = before_services[name], after_services[name]
        comparable = ("id", "started_at", "running", "restart_count")
        same = all(old.get(key) == new.get(key) for key in comparable)
        if name == TARGET_SERVICE:
            if not same:
                changed.append(name)
        elif same:
            unchanged.append(name)
        else:
            changed.append(name)
    only_target_changed = (
        target_present
        and target_changed
        and bool(other_names)
        and bool(unchanged)
        and set(changed) == {TARGET_SERVICE}
    )
    checks["target_service_present_and_running"] = target_running
    checks["sdk_service_instance_changed"] = target_changed
    checks["only_sdk_service_changed"] = only_target_changed
    before_window = _window_check(before, "before")
    after_window = _window_check(after, "after")
    checks["before_window_idle_and_unlocked"] = before_window["clear"]
    checks["after_window_idle_and_unlocked"] = after_window["clear"]
    before_readback = _readback_check(before, "before")
    after_readback = _readback_check(after, "after")
    checks["before_both_arm_sdk_readback"] = before_readback["complete"]
    checks["after_both_arm_sdk_readback"] = after_readback["complete"]
    restart_accepted = bool(
        not errors
        and target_running
        and target_changed
        and only_target_changed
        and before_window["clear"]
        and after_window["clear"]
        and after_readback["complete"]
    )
    protection = _protection_assessment(before, after)
    if not restart_accepted:
        gate = "blocked"
    elif protection["explicitly_cleared"]:
        gate = "preflight_required"
    else:
        gate = "blocked"
    return {
        "schema": SCHEMA,
        "pure_local": True,
        "restart_accepted": restart_accepted,
        "checks": checks,
        "errors": errors,
        "changed_services": sorted(set(changed)),
        "unchanged_services": sorted(set(unchanged)),
        "windows": {"before": before_window, "after": after_window},
        "readbacks": {"before": before_readback, "after": after_readback},
        "protection": protection,
        "execution_gate": gate,
        "execution_allowed": False,
        "automatic_recovery_allowed": False,
        "remote_commands_executed": [],
    }
