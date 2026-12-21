"""One-way incident output. The Codex host owns model calls, never the robot SDK."""
import hashlib
import json
import re
import sys

MODEL = "deepseek/deepseek-flash"
EFFORT = "high"
MARKER = "EX001_HANDOFF_V1 "


def public_error(error):
    message = str(error)[:500]
    if re.search(r"(?i)(passw|token|authorization|bearer|api.key|://|secret|密码|凭据)", message):
        return "details withheld; consult local diagnostics"
    return " ".join(message.splitlines())


def incident_packet(event):
    """Send selected fields, excluding raw logs, command bodies and credentials."""
    binding = event["binding"]
    identity = {k: binding[k] for k in (
        "session", "scene_id", "skill_version", "part", "phase", "generation", "scene_version"
    ) if k in binding}
    diagnostics = event.get("diagnostics")
    telemetry = {}
    if isinstance(diagnostics, dict):
        for key, value in diagnostics.items():
            if re.fullmatch(r"(left|right)_arm_joint[1-6]_(temp|error_code)", str(key)):
                if re.fullmatch(r"-?\d{1,4}(\.\d+)?", str(value)):
                    telemetry[key] = float(value)
    packet = dict(
        event="diagnostic_handoff", model=MODEL, effort=EFFORT, source=event["source"],
        binding=identity, origin=event["origin"], category=event["category"],
        reason=public_error(event["reason"]), accepted=event.get("accepted", []),
        request_id=event.get("request_id"), pending=event.get("pending") is not None,
        diagnostics=telemetry,
    )
    data = json.dumps(packet, allow_nan=False, sort_keys=True).encode()
    packet["incident_id"] = hashlib.sha256(data).hexdigest()
    return packet


def emit(event):
    packet = incident_packet(event)
    print(MARKER + json.dumps(packet, separators=(",", ":"), allow_nan=False),
          file=sys.stdout, flush=True)
    return packet["incident_id"]
