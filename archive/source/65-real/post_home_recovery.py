"""Post-homing SDK transition. This module sends no position or gripper commands."""

from dataclasses import dataclass
import math
import time


class RecoveryBlocked(RuntimeError):
    pass


@dataclass(frozen=True)
class SwitchPreconditions:
    serial: str
    isolation_and_estop_verified: bool
    empty_jaws_verified: bool
    recorder_verified: bool
    device_health_verified: bool
    pending_targets_excluded: bool


@dataclass(frozen=True)
class StationarySample:
    wall_s: float
    angles: tuple[float, ...]  # Six left and six right arm joints, from SDK readback.
    lift_m: float


@dataclass(frozen=True)
class ControllerActivation:
    wall_s: float
    active: frozenset[str]
    inactive: frozenset[str]


def restore_after_homing(robot_control, joint_request, preconditions, *,
                         read_stationary, read_activation, record):
    """Return a measured start only after a fresh, independently confirmed transition.

    Call after physical homing and before any task write. Time and both evidence
    readers must use the same robot wall clock. The activation reader must use the
    controller's actual transition evidence, not the SDK mode getter.
    """
    if preconditions.serial != 'CONFIGURE_DEVICE_SERIAL':
        raise RecoveryBlocked('65 identity not verified')
    if joint_request.mode.name != 'MANIPULATOR_JOINT_POSITIONS':
        raise RecoveryBlocked('only the SDK joint position mode is allowed')
    for confirmed, reason in (
        (preconditions.isolation_and_estop_verified, 'isolation or emergency stop unverified'),
        (preconditions.empty_jaws_verified, 'empty jaws unverified'),
        (preconditions.recorder_verified, 'three-stream recording unverified'),
        (preconditions.device_health_verified, 'current device health unverified'),
        (preconditions.pending_targets_excluded, 'previous targets could still be delivered'),
    ):
        if not confirmed:
            raise RecoveryBlocked(reason)

    before = read_stationary()
    switch_started = time.time()
    if not 0 <= switch_started - before.wall_s < .30 or not valid_home(before):
        raise RecoveryBlocked('fresh home readback unavailable')
    record('post_home_mode_switch_start', wall_s=switch_started, angles=before.angles)
    try:
        reply = robot_control.set_manipulator_control_mode(joint_request, timeout=4)
        if not reply.is_success:
            raise RecoveryBlocked(f'SDK mode switch rejected: {reply.error_message}')
        activation = read_activation(switch_started)
        if (not switch_started <= activation.wall_s <= time.time()
                or not {'left_arm_joint_controller', 'right_arm_joint_controller'} <= activation.active
                or 'dual_arm_joint_trajectory_controller' not in activation.inactive):
            raise RecoveryBlocked('no fresh activation of both joint controllers')
        if robot_control.get_manipulator_control_mode(timeout=2).mode != joint_request.mode:
            raise RecoveryBlocked('SDK mode readback disagrees')
        after = read_stationary()
        if (after.wall_s < activation.wall_s or not 0 <= time.time() - after.wall_s < .30
                or not valid_home(after)):
            raise RecoveryBlocked('valid post-switch stationary readback unavailable')
        if max(abs(a - b) for a, b in zip(before.angles, after.angles, strict=True)) >= .004:
            raise RecoveryBlocked('unexpected joint change during controller activation')
    except Exception as exc:
        record('post_home_mode_switch_blocked', reason=str(exc))
        raise
    record('post_home_mode_switch_verified', wall_s=after.wall_s, angles=after.angles)
    return after


def valid_home(sample):
    return (len(sample.angles) == 12 and all(math.isfinite(q) and abs(q) < .04 for q in sample.angles)
            and abs(sample.lift_m - .5) < .002)
