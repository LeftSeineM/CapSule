"""One-shot EX001 #65 initialization for an already-owned SDK session.

The caller owns the exclusive x2robot client, continuous three-view recording,
receipt journal, and read-only device health check. This module performs no
connection, retry, gripper command, emergency-stop reset, limit change, or
task action.
"""
from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import math
import re
import subprocess
from time import monotonic as _monotonic
from time import sleep as _sleep
from time import time as _wall_time


SERIAL = "CONFIGURE_DEVICE_SERIAL"
START_LIFT_M = 0.780
START_LIFT_TOL_M = 0.015
START_MAX_ARM_RAD = 0.150
HOME_MAX_ARM_RAD = 0.060
TARGET_LIFT_M = 0.500
TARGET_LIFT_TOL_M = 0.005
EMPTY_GRIP_MAX_RAD = 0.030

START_STABILITY_GAP_S = 0.200
START_ARM_STABILITY_RAD = 0.008
START_LIFT_STABILITY_M = 0.003
START_HEAD_STABILITY_RAD = 0.010
START_GRIP_STABILITY_RAD = 0.008

WORK_MODE_TIMEOUT_S = 5.0
WORK_MODE_ARM_HOLD_RAD = 0.012
HOME_RPC_TIMEOUT_S = 20.0
HOME_SETTLE_TIMEOUT_S = 10.0
HOME_POLL_INTERVAL_S = 0.150
HOME_STABLE_READBACKS = 3
HOME_LIFT_HOLD_M = 0.005
OPTIONAL_LIFT_JOINT_TOL_M = 0.004

MODE_SWITCH_TIMEOUT_S = 5.0
SWITCH_ARM_HOLD_RAD = 0.012
SWITCH_LIFT_HOLD_M = 0.003
SWITCH_HEAD_HOLD_RAD = 0.012
SWITCH_GRIP_HOLD_RAD = 0.012

HEAD_PITCH_RAD = 0.179474
HEAD_YAW_RAD = 0.0
HEAD_READBACK_TOL_RAD = 0.003
HEAD_RPC_TIMEOUT_S = 3.0
HEAD_SETTLE_TIMEOUT_S = 4.0
HEAD_POLL_INTERVAL_S = 0.080
HEAD_STABLE_READBACKS = 2

LIFT_RPC_TIMEOUT_S = 6.0
LIFT_SETTLE_TIMEOUT_S = 22.0
LIFT_POLL_INTERVAL_S = 0.230
LIFT_STABLE_READBACKS = 3
LIFT_UPWARD_TOL_M = 0.005
LIFT_ARM_HOLD_RAD = 0.025
LIFT_HEAD_HOLD_RAD = 0.010

CONTROLLER_LOG_TIMEOUT_S = 3.0
CONTROLLER_LOG_CLOCK_TOL_S = 0.050
CONTROLLER_CONTAINER = "ex001-ex001_app-1"
REQUIRED_JOINT_CONTROLLERS = frozenset({
    "left_arm_joint_controller",
    "right_arm_joint_controller",
    "lift_absolute_movej_controller",
})

ARM_KEYS = tuple(
    f"{side}_arm_joint{joint}"
    for side in ("left", "right")
    for joint in range(1, 7)
)
REQUIRED_JOINT_KEYS = ARM_KEYS + (
    "left_arm_gripper",
    "right_arm_gripper",
    "head_pitch_joint",
    "head_yaw_joint",
)

_TIMESTAMP_PATTERN = re.compile(
    r"^(\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2})(?:\.(\d+))?(Z|[+-]\d{2}:\d{2})$"
)
_SWITCH_PATTERN = re.compile(
    r"evaluate_switch_result\]\s+(Activated|Deactivated) controllers:\s*\[([^\]]*)\]"
)


class InitializationBlocked(RuntimeError):
    """The current initialization attempt stopped without an automatic retry."""


@dataclass(frozen=True)
class RobotState:
    wall_s: float
    arms: tuple[float, ...]
    grips: tuple[float, ...]
    lift_m: float
    head_pitch_rad: float
    head_yaw_rad: float


@dataclass(frozen=True)
class ControllerEvent:
    wall_s: float
    order: int
    action: str
    controllers: frozenset[str]
    evidence: str


def _load_sdk():
    from x2robot import sdk

    return sdk


def _require(condition: bool, reason: str) -> None:
    if not condition:
        raise InitializationBlocked(reason)


def _max_delta(first, second) -> float:
    return max(abs(left_value - right_value)
               for left_value, right_value in zip(first, second, strict=True))


def _state_payload(sample: RobotState) -> dict:
    return {
        "wall_s": sample.wall_s,
        "height_m": sample.lift_m,
        "joints": list(sample.arms),
        "grips": list(sample.grips),
        "head_pitch_rad": sample.head_pitch_rad,
        "head_yaw_rad": sample.head_yaw_rad,
        "max_arm_rad": max(abs(value) for value in sample.arms),
    }


def _jaws_empty(sample: RobotState) -> bool:
    return (len(sample.grips) == 2
            and all(abs(value) < EMPTY_GRIP_MAX_RAD for value in sample.grips))


def _reply_record(reply) -> dict:
    return {
        "accepted": getattr(reply, "is_success", None) is True,
        "error_message": str(getattr(reply, "error_message", "") or "")[:240],
    }


def _confirmed(reply, action: str) -> None:
    if getattr(reply, "is_success", None) is not True:
        detail = str(getattr(reply, "error_message", "") or "")
        raise InitializationBlocked(
            f"{action} rejected: {detail[:240] or 'no error message'}"
        )


def _assert_serial(client) -> str:
    info = client.system.get_static_info(timeout=2.0)
    actual = getattr(info, "device_sn", None)
    if actual != SERIAL:
        raise InitializationBlocked(f"wrong SDK serial: {actual!r}")
    return actual


def _require_recording(take, phase: str) -> None:
    try:
        status = take.status()
    except Exception as exc:
        raise InitializationBlocked(
            f"three-view recording status failed during {phase}"
        ) from exc
    if not isinstance(status, dict) or status.get("healthy") is not True:
        raise InitializationBlocked(
            f"three-view recording unhealthy during {phase}"
        )


def read_state(client) -> RobotState:
    """Read arms, jaws, lift, and head from the vendor SDK only."""
    message = client.state.get_all_joint_states(timeout=2.0)
    names = list(message.name)
    positions = list(message.position)
    _require(
        len(names) == len(positions) and len(set(names)) == len(names),
        "invalid or duplicate joint feedback names",
    )
    values = dict(zip(names, positions, strict=True))
    missing = [key for key in REQUIRED_JOINT_KEYS if key not in values]
    _require(not missing, f"incomplete joint feedback: {missing}")
    try:
        arms = tuple(float(values[key]) for key in ARM_KEYS)
        grips = tuple(
            float(values[key])
            for key in ("left_arm_gripper", "right_arm_gripper")
        )
        head_pitch = float(values["head_pitch_joint"])
        head_yaw = float(values["head_yaw_joint"])
        lift_reply = client.lift.get_lift_position(timeout=2.0)
        lift_m = float(lift_reply.position)
    except (AttributeError, TypeError, ValueError) as exc:
        raise InitializationBlocked("invalid SDK state readback") from exc
    numeric = (*arms, *grips, lift_m, head_pitch, head_yaw)
    _require(
        all(math.isfinite(value) for value in numeric),
        "non-finite SDK state readback",
    )
    if "lift_joint" in values:
        try:
            joint_lift_m = float(values["lift_joint"])
        except (TypeError, ValueError) as exc:
            raise InitializationBlocked("invalid lift_joint feedback") from exc
        _require(
            math.isfinite(joint_lift_m)
            and abs(joint_lift_m - lift_m) < OPTIONAL_LIFT_JOINT_TOL_M,
            "inconsistent lift readback",
        )
    return RobotState(
        wall_s=_wall_time(),
        arms=arms,
        grips=grips,
        lift_m=lift_m,
        head_pitch_rad=head_pitch,
        head_yaw_rad=head_yaw,
    )


def _parse_docker_timestamp(token: str) -> float | None:
    match = _TIMESTAMP_PATTERN.fullmatch(token)
    if match is None:
        return None
    fraction = (match.group(2) or "")[:6].ljust(6, "0")
    zone = "+00:00" if match.group(3) == "Z" else match.group(3)
    normalized = f"{match.group(1)}.{fraction}{zone}"
    try:
        return datetime.fromisoformat(normalized).timestamp()
    except (OverflowError, ValueError):
        return None


def _parse_controller_events(log_text: str) -> list[ControllerEvent]:
    events = []
    for order, line in enumerate(log_text.splitlines()):
        match = _SWITCH_PATTERN.search(line)
        if match is None:
            continue
        parts = line.split(None, 1)
        timestamp = _parse_docker_timestamp(parts[0]) if parts else None
        if timestamp is None:
            raise InitializationBlocked(
                "controller transition log line has no valid timestamp"
            )
        events.append(ControllerEvent(
            wall_s=timestamp,
            order=order,
            action=match.group(1),
            controllers=frozenset(match.group(2).split()),
            evidence=line,
        ))
    return events


def read_controller_log() -> str:
    """Read the existing controller container log without a control channel."""
    try:
        return subprocess.check_output(
            [
                "docker",
                "logs",
                "--timestamps",
                "--tail",
                "180",
                CONTROLLER_CONTAINER,
            ],
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=CONTROLLER_LOG_TIMEOUT_S,
        )
    except Exception as exc:
        raise InitializationBlocked(
            f"controller activation log unavailable: {exc}"
        ) from exc


def verify_controller_activation(
    log_text: str,
    switch_started_wall: float,
    checked_wall: float | None = None,
) -> dict:
    """Require a fresh completed activation containing all joint controllers."""
    events = _parse_controller_events(log_text)
    now = _wall_time() if checked_wall is None else float(checked_wall)
    fresh = [
        event
        for event in events
        if switch_started_wall - CONTROLLER_LOG_CLOCK_TOL_S
        <= event.wall_s
        <= now + CONTROLLER_LOG_CLOCK_TOL_S
    ]
    if not fresh:
        raise InitializationBlocked(
            "no fresh controller activation after joint-mode request"
        )
    fresh.sort(key=lambda event: (event.wall_s, event.order))
    latest = fresh[-1]
    if latest.action != "Activated":
        raise InitializationBlocked(
            "latest controller transition is not an activation"
        )
    missing = sorted(REQUIRED_JOINT_CONTROLLERS - latest.controllers)
    if missing:
        raise InitializationBlocked(
            f"controller activation missing: {missing}"
        )
    return {
        "wall_s": latest.wall_s,
        "activated": sorted(latest.controllers),
        "required": sorted(REQUIRED_JOINT_CONTROLLERS),
        "evidence": latest.evidence,
    }


def initialize(client, take, note, check_health) -> dict:
    """Initialize #65 for work from an owned, healthy SDK session.

    Sequence: verify identity, recording, health, stationary empty start;
    enter SDK work mode; native homing once; switch to joint-position control
    once and verify the controller activation log; command the calibrated head
    pose once; lower absolutely to 0.500 m once; verify direction, both arms
    holding, empty jaws, head pose, mode, and three consecutive in-position
    readbacks. Any anomaly raises without sending a replacement request.
    """
    for label, function in (
        ("take.status", getattr(take, "status", None)),
        ("note", note),
        ("check_health", check_health),
    ):
        if not callable(function):
            raise TypeError(f"{label} must be callable")

    start_monotonic = _monotonic()
    phase = "preflight"
    health_checks = 0
    recording_checks = 0
    serial_checks = 0

    def guard(label: str) -> None:
        nonlocal health_checks, recording_checks, serial_checks
        _require_recording(take, label)
        recording_checks += 1
        _assert_serial(client)
        serial_checks += 1
        checked = check_health()
        health_checks += 1
        if checked is False:
            raise InitializationBlocked(f"device health check failed during {label}")
        _require_recording(take, label)
        recording_checks += 1

    try:
        guard("preflight")
        first_start = read_state(client)
        _sleep(START_STABILITY_GAP_S)
        guard("start_stability")
        initial = read_state(client)
        arm_delta = _max_delta(first_start.arms, initial.arms)
        lift_delta = abs(first_start.lift_m - initial.lift_m)
        head_delta = max(
            abs(first_start.head_pitch_rad - initial.head_pitch_rad),
            abs(first_start.head_yaw_rad - initial.head_yaw_rad),
        )
        grip_delta = _max_delta(first_start.grips, initial.grips)
        _require(
            arm_delta < START_ARM_STABILITY_RAD,
            f"arms moving at start: max delta {arm_delta:.6f} rad",
        )
        _require(
            lift_delta < START_LIFT_STABILITY_M,
            f"lift moving at start: delta {lift_delta:.6f} m",
        )
        _require(
            head_delta < START_HEAD_STABILITY_RAD,
            f"head moving at start: delta {head_delta:.6f} rad",
        )
        _require(
            grip_delta < START_GRIP_STABILITY_RAD,
            f"grippers moving at start: delta {grip_delta:.6f} rad",
        )
        _require(
            abs(initial.lift_m - START_LIFT_M) < START_LIFT_TOL_M,
            f"startup lift outside reviewed band: {initial.lift_m:.6f} m",
        )
        start_max_arm = max(abs(value) for value in initial.arms)
        _require(
            start_max_arm < START_MAX_ARM_RAD,
            f"startup arm posture outside reviewed band: {start_max_arm:.6f} rad",
        )
        _require(
            _jaws_empty(initial),
            f"grippers are not closed/empty at start: {list(initial.grips)}",
        )
        note(
            "before",
            **_state_payload(initial),
            arm_delta_rad=arm_delta,
            lift_delta_m=lift_delta,
            head_delta_rad=head_delta,
            grip_delta_rad=grip_delta,
        )
        note(
            "stability_verified",
            max_arm_delta_rad=arm_delta,
            lift_delta_m=lift_delta,
            head_delta_rad=head_delta,
            grip_delta_rad=grip_delta,
            empty_grips=True,
        )

        sdk = _load_sdk()
        joint_mode = sdk.ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS

        phase = "work_mode"
        guard("work_mode_preflight")
        note("work_mode_request", mode="SDK")
        work_reply = client.system.set_work_mode(
            sdk.RobotModeParam(mode=sdk.RobotWorkMode.SDK),
            timeout=WORK_MODE_TIMEOUT_S,
        )
        note("work_mode_reply", **_reply_record(work_reply))
        _confirmed(work_reply, "set_work_mode")

        phase = "homing"
        guard("home_preflight")
        before_home = read_state(client)
        _require(
            _max_delta(before_home.arms, initial.arms) < WORK_MODE_ARM_HOLD_RAD,
            "arms moved while entering SDK work mode",
        )
        _require(
            abs(before_home.lift_m - initial.lift_m) < HOME_LIFT_HOLD_M,
            "lift moved while entering SDK work mode",
        )
        _require(
            abs(before_home.head_pitch_rad - initial.head_pitch_rad)
            < SWITCH_HEAD_HOLD_RAD
            and abs(before_home.head_yaw_rad - initial.head_yaw_rad)
            < SWITCH_HEAD_HOLD_RAD,
            "head moved while entering SDK work mode",
        )
        _require(
            _jaws_empty(before_home),
            f"grippers no longer empty/closed before homing: {list(before_home.grips)}",
        )
        note("home_request", **_state_payload(before_home))
        home_reply = client.robot_control.homing(timeout=HOME_RPC_TIMEOUT_S)
        note("home_reply", **_reply_record(home_reply))
        _confirmed(home_reply, "native homing")
        home_deadline = _monotonic() + HOME_SETTLE_TIMEOUT_S
        home_stable = 0
        home_state = None
        while _monotonic() < home_deadline:
            guard("home_feedback")
            sample = read_state(client)
            _require(
                abs(sample.lift_m - before_home.lift_m) < HOME_LIFT_HOLD_M,
                "unexpected lift movement during homing",
            )
            _require(
                _jaws_empty(sample),
                f"grippers not empty/closed during homing: {list(sample.grips)}",
            )
            max_arm = max(abs(value) for value in sample.arms)
            if max_arm < HOME_MAX_ARM_RAD:
                home_stable += 1
            else:
                home_stable = 0
            note(
                "home_feedback",
                stable=home_stable,
                **_state_payload(sample),
            )
            if home_stable >= HOME_STABLE_READBACKS:
                home_state = sample
                break
            _sleep(HOME_POLL_INTERVAL_S)
        _require(
            home_state is not None,
            "arms did not settle in the native home range",
        )
        note(
            "home_verified",
            stable_samples=home_stable,
            **_state_payload(home_state),
        )

        phase = "mode_switch"
        guard("mode_switch_preflight")
        before_switch = read_state(client)
        _require(
            max(abs(value) for value in before_switch.arms) < HOME_MAX_ARM_RAD,
            "arms outside home range before joint-mode switch",
        )
        _require(
            _jaws_empty(before_switch),
            f"grippers not empty/closed before switch: {list(before_switch.grips)}",
        )
        _require(
            abs(before_switch.lift_m - home_state.lift_m) < SWITCH_LIFT_HOLD_M,
            "lift moved before joint-mode switch",
        )
        note(
            "mode_request",
            mode=str(joint_mode),
            before=_state_payload(before_switch),
        )
        switch_started_wall = _wall_time()
        mode_reply = client.robot_control.set_manipulator_control_mode(
            sdk.ManipulatorControlModeParam(mode=joint_mode),
            timeout=MODE_SWITCH_TIMEOUT_S,
        )
        note("mode_reply", **_reply_record(mode_reply))
        _confirmed(mode_reply, "set_manipulator_control_mode")
        guard("mode_switch_feedback")
        mode_readback = client.robot_control.get_manipulator_control_mode(
            timeout=2.0
        ).mode
        _require(
            mode_readback == joint_mode,
            f"joint-mode readback mismatch: {mode_readback!r}",
        )
        after_switch = read_state(client)
        switch_arm_delta = _max_delta(after_switch.arms, before_switch.arms)
        switch_lift_delta = abs(after_switch.lift_m - before_switch.lift_m)
        switch_head_delta = max(
            abs(after_switch.head_pitch_rad - before_switch.head_pitch_rad),
            abs(after_switch.head_yaw_rad - before_switch.head_yaw_rad),
        )
        switch_grip_delta = _max_delta(after_switch.grips, before_switch.grips)
        _require(
            max(abs(value) for value in after_switch.arms) < HOME_MAX_ARM_RAD,
            "arms left home range during joint-mode switch",
        )
        _require(
            switch_arm_delta < SWITCH_ARM_HOLD_RAD,
            f"arms moved during joint-mode switch: {switch_arm_delta:.6f} rad",
        )
        _require(
            switch_lift_delta < SWITCH_LIFT_HOLD_M,
            f"lift moved during joint-mode switch: {switch_lift_delta:.6f} m",
        )
        _require(
            switch_head_delta < SWITCH_HEAD_HOLD_RAD,
            f"head moved during joint-mode switch: {switch_head_delta:.6f} rad",
        )
        _require(
            switch_grip_delta < SWITCH_GRIP_HOLD_RAD
            and _jaws_empty(after_switch),
            "grippers changed during joint-mode switch",
        )
        controller_evidence = verify_controller_activation(
            read_controller_log(),
            switch_started_wall,
            _wall_time(),
        )
        note(
            "mode_verified",
            mode_readback=str(mode_readback),
            before=_state_payload(before_switch),
            after=_state_payload(after_switch),
            arm_delta_rad=switch_arm_delta,
            lift_delta_m=switch_lift_delta,
            head_delta_rad=switch_head_delta,
            grip_delta_rad=switch_grip_delta,
        )
        note("controller_verified", **controller_evidence)

        phase = "head_pose"
        guard("head_preflight")
        before_head = read_state(client)
        _require(
            max(abs(value) for value in before_head.arms) < HOME_MAX_ARM_RAD,
            "arms left home range before head calibration",
        )
        _require(
            _jaws_empty(before_head),
            f"grippers not empty/closed before head calibration: {list(before_head.grips)}",
        )
        _require(
            abs(before_head.lift_m - after_switch.lift_m) < SWITCH_LIFT_HOLD_M,
            "lift moved before head calibration",
        )
        note(
            "head_request",
            target_pitch_rad=HEAD_PITCH_RAD,
            target_yaw_rad=HEAD_YAW_RAD,
            before=_state_payload(before_head),
        )
        head_reply = client.head.set_pose(
            sdk.HeadPose(pitch=HEAD_PITCH_RAD, yaw=HEAD_YAW_RAD),
            timeout=HEAD_RPC_TIMEOUT_S,
        )
        note("head_reply", **_reply_record(head_reply))
        _confirmed(head_reply, "head.set_pose")
        head_deadline = _monotonic() + HEAD_SETTLE_TIMEOUT_S
        head_stable = 0
        head_state = None
        while _monotonic() < head_deadline:
            guard("head_feedback")
            sample = read_state(client)
            _require(
                max(abs(value) for value in sample.arms) < HOME_MAX_ARM_RAD,
                "arms left home range during head calibration",
            )
            _require(
                abs(sample.lift_m - before_head.lift_m) < HOME_LIFT_HOLD_M,
                "unexpected lift movement during head calibration",
            )
            _require(
                _jaws_empty(sample),
                f"grippers not empty/closed during head calibration: {list(sample.grips)}",
            )
            pitch_error = abs(sample.head_pitch_rad - HEAD_PITCH_RAD)
            yaw_error = abs(sample.head_yaw_rad - HEAD_YAW_RAD)
            if (pitch_error < HEAD_READBACK_TOL_RAD
                    and yaw_error < HEAD_READBACK_TOL_RAD):
                head_stable += 1
            else:
                head_stable = 0
            note(
                "head_feedback",
                pitch_rad=sample.head_pitch_rad,
                yaw_rad=sample.head_yaw_rad,
                pitch_error_rad=pitch_error,
                yaw_error_rad=yaw_error,
                stable=head_stable,
                height_m=sample.lift_m,
                max_arm_rad=max(abs(value) for value in sample.arms),
            )
            if head_stable >= HEAD_STABLE_READBACKS:
                head_state = sample
                break
            _sleep(HEAD_POLL_INTERVAL_S)
        _require(
            head_state is not None,
            "head did not reach the calibrated working pose",
        )
        note(
            "head_verified",
            target_pitch_rad=HEAD_PITCH_RAD,
            target_yaw_rad=HEAD_YAW_RAD,
            actual_pitch_rad=head_state.head_pitch_rad,
            actual_yaw_rad=head_state.head_yaw_rad,
            pitch_error_rad=abs(head_state.head_pitch_rad - HEAD_PITCH_RAD),
            yaw_error_rad=abs(head_state.head_yaw_rad - HEAD_YAW_RAD),
            stable_samples=head_stable,
            state=_state_payload(head_state),
        )

        phase = "lift"
        guard("lift_preflight")
        baseline = read_state(client)
        _require(
            max(abs(value) for value in baseline.arms) < HOME_MAX_ARM_RAD,
            "arms outside home range before lowering",
        )
        _require(
            abs(baseline.lift_m - START_LIFT_M) < START_LIFT_TOL_M
            and abs(baseline.lift_m - initial.lift_m) < HOME_LIFT_HOLD_M,
            f"unexpected lowering start height: {baseline.lift_m:.6f} m",
        )
        _require(
            abs(baseline.head_pitch_rad - HEAD_PITCH_RAD) < HEAD_READBACK_TOL_RAD
            and abs(baseline.head_yaw_rad - HEAD_YAW_RAD) < HEAD_READBACK_TOL_RAD,
            "head pose is not calibrated before lowering",
        )
        _require(
            _jaws_empty(baseline),
            f"grippers not empty/closed before lowering: {list(baseline.grips)}",
        )
        lift_mode_readback = (
            client.robot_control.get_manipulator_control_mode(timeout=2.0).mode
        )
        _require(
            lift_mode_readback == joint_mode,
            f"joint mode changed before lowering: {lift_mode_readback!r}",
        )
        note(
            "lift_request",
            target_m=TARGET_LIFT_M,
            initial_m=baseline.lift_m,
            mode_readback=str(lift_mode_readback),
            **_state_payload(baseline),
        )
        lift_command_wall = _wall_time()
        lift_command_monotonic = _monotonic()
        lift_reply = client.lift.set_lift_position(
            sdk.LiftPosition(position=TARGET_LIFT_M),
            timeout=LIFT_RPC_TIMEOUT_S,
        )
        note("lift_reply", **_reply_record(lift_reply))
        _confirmed(lift_reply, "set_lift_position")
        phase = "lift_feedback"
        lift_deadline = _monotonic() + LIFT_SETTLE_TIMEOUT_S
        lift_stable = 0
        previous_height = baseline.lift_m
        last_lift_sample = None
        while _monotonic() < lift_deadline:
            guard("lift_feedback")
            sample = read_state(client)
            _require(
                sample.wall_s >= lift_command_wall,
                "lift feedback predates absolute command",
            )
            _require(
                TARGET_LIFT_M - TARGET_LIFT_TOL_M
                <= sample.lift_m
                <= previous_height + LIFT_UPWARD_TOL_M,
                "lift moved outside descending envelope: "
                f"previous={previous_height:.6f} m, readback={sample.lift_m:.6f} m",
            )
            arm_delta = _max_delta(sample.arms, baseline.arms)
            _require(
                arm_delta < LIFT_ARM_HOLD_RAD,
                f"arms left hold during lowering: {arm_delta:.6f} rad",
            )
            _require(
                abs(sample.head_pitch_rad - HEAD_PITCH_RAD) < LIFT_HEAD_HOLD_RAD
                and abs(sample.head_yaw_rad - HEAD_YAW_RAD) < LIFT_HEAD_HOLD_RAD,
                "head left calibrated hold during lowering",
            )
            _require(
                _jaws_empty(sample),
                f"grippers not empty/closed during lowering: {list(sample.grips)}",
            )
            if abs(sample.lift_m - TARGET_LIFT_M) < TARGET_LIFT_TOL_M:
                lift_stable += 1
            else:
                lift_stable = 0
            note(
                "lift_readback",
                wall_s=sample.wall_s,
                height_m=sample.lift_m,
                previous_m=previous_height,
                direction_delta_m=sample.lift_m - previous_height,
                stable=lift_stable,
                max_arm_delta_rad=arm_delta,
                head_pitch_rad=sample.head_pitch_rad,
                head_yaw_rad=sample.head_yaw_rad,
                grips=list(sample.grips),
            )
            previous_height = sample.lift_m
            last_lift_sample = sample
            if lift_stable >= LIFT_STABLE_READBACKS:
                break
            _sleep(LIFT_POLL_INTERVAL_S)
        _require(
            last_lift_sample is not None and lift_stable >= LIFT_STABLE_READBACKS,
            "height did not settle at 0.500 m within the reviewed interval",
        )
        lift_elapsed_s = last_lift_sample.wall_s - lift_command_wall
        if lift_elapsed_s <= 0.0:
            lift_elapsed_s = _monotonic() - lift_command_monotonic

        phase = "final_verification"
        guard("final_verification")
        final_state = read_state(client)
        _require(
            abs(final_state.lift_m - TARGET_LIFT_M) < TARGET_LIFT_TOL_M,
            f"final height outside target window: {final_state.lift_m:.6f} m",
        )
        final_arm_delta = _max_delta(final_state.arms, baseline.arms)
        _require(
            max(abs(value) for value in final_state.arms) < HOME_MAX_ARM_RAD
            and final_arm_delta < LIFT_ARM_HOLD_RAD,
            "final arm hold check failed",
        )
        _require(
            abs(final_state.head_pitch_rad - HEAD_PITCH_RAD) < HEAD_READBACK_TOL_RAD
            and abs(final_state.head_yaw_rad - HEAD_YAW_RAD) < HEAD_READBACK_TOL_RAD,
            "final head readback outside calibrated tolerance",
        )
        _require(
            _jaws_empty(final_state),
            f"final grippers not empty/closed: {list(final_state.grips)}",
        )
        final_mode_readback = (
            client.robot_control.get_manipulator_control_mode(timeout=2.0).mode
        )
        _require(
            final_mode_readback == joint_mode,
            f"joint mode changed by end of initialization: {final_mode_readback!r}",
        )
        elapsed_s = _monotonic() - start_monotonic
        summary = {
            "status": "initialized",
            "serial": SERIAL,
            "initial": _state_payload(initial),
            "home": _state_payload(home_state),
            "after_switch": _state_payload(after_switch),
            "head": {
                "target_pitch_rad": HEAD_PITCH_RAD,
                "target_yaw_rad": HEAD_YAW_RAD,
                "actual_pitch_rad": head_state.head_pitch_rad,
                "actual_yaw_rad": head_state.head_yaw_rad,
                "stable_samples": head_stable,
            },
            "lift": {
                "target_m": TARGET_LIFT_M,
                "initial_m": baseline.lift_m,
                "final_m": final_state.lift_m,
                "stable_samples": lift_stable,
                "elapsed_s": lift_elapsed_s,
                "max_arm_delta_rad": final_arm_delta,
            },
            "controller": controller_evidence,
            "mode_readback": str(final_mode_readback),
            "health_checks": health_checks,
            "recording_checks": recording_checks,
            "serial_checks": serial_checks,
            "elapsed_s": elapsed_s,
            "final": _state_payload(final_state),
        }
        note(
            "working_height_verified",
            wall_s=final_state.wall_s,
            height_m=final_state.lift_m,
            joints=list(final_state.arms),
            grips=list(final_state.grips),
            head_pitch_rad=final_state.head_pitch_rad,
            head_yaw_rad=final_state.head_yaw_rad,
            stable_samples=lift_stable,
            elapsed_s=lift_elapsed_s,
        )
        note("init_complete", **summary)
        return summary
    except Exception as exc:
        try:
            note(
                "blocked",
                phase=phase,
                error_type=type(exc).__name__,
                reason=str(exc)[:500],
            )
        except Exception:
            pass
        raise
