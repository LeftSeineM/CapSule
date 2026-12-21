"""Attach the post-home gate to the SDK stage executor used on follower 65."""

from datetime import datetime
import math
import re

from post_home_recovery import ControllerActivation, RecoveryBlocked, StationarySample, restore_after_homing


JOINT_CONTROLLERS = frozenset({'left_arm_joint_controller', 'right_arm_joint_controller'})
TRAJECTORY = 'dual_arm_joint_trajectory_controller'
JOINT_ACTIVATION = JOINT_CONTROLLERS | {'lift_absolute_movej_controller'}
JOINT_DEACTIVATION = {TRAJECTORY, 'lift_relative_movej_controller'}


def latest_transition(log_lines):
    """Use completed manager transitions rather than requested controller lists."""
    target = None
    active, inactive = frozenset(), frozenset()
    start = completed = None
    seen = set()
    for line in log_lines:
        mode = re.search(r'OnSwitchControllerMode, target_mode: (\d+)', line)
        result = re.search(r'evaluate_switch_result\] (Activated|Deactivated) controllers: \[([^\]]*)\]', line)
        if mode or result:
            stamp = datetime.fromisoformat(line.split()[0].replace('Z', '+00:00')).timestamp()
        if mode:
            target = int(mode[1])
            start = stamp
            active, inactive = frozenset(), frozenset()
            completed = None
            seen.clear()
        elif result and start is not None:
            operation = result[1]
            if stamp < (completed or start) or operation in seen:
                raise RecoveryBlocked('ambiguous or out-of-order controller switch results')
            seen.add(operation)
            controllers = frozenset(result[2].split())
            if operation == 'Activated':
                active |= controllers
                inactive -= controllers
            else:
                inactive |= controllers
                active -= controllers
            completed = stamp
    return target, start, ControllerActivation(completed or 0.0, active, inactive)


def verify_joint_transition(log_lines, requested_at):
    target, started_at, activation = latest_transition(log_lines)
    if (target != 4 or started_at is None or started_at < requested_at
            or not JOINT_CONTROLLERS <= activation.active <= JOINT_ACTIVATION
            or not {TRAJECTORY} <= activation.inactive <= JOINT_DEACTIVATION):
        raise RecoveryBlocked('controller log does not confirm the current joint-mode transition')
    return activation


class GuardedTowerExecutor:
    """Run the existing sdk65_post grip and segment stages behind the recovery gate.

    The caller uses the hardware session's existing checks and stationary SDK reader.
    Controller logs must be complete through each check, from the verified server boot.
    """

    def __init__(self, post, joint_request, read_stationary, read_controller_log):
        self.post = post
        self.joint_request = joint_request
        self.read_stationary = read_stationary
        self.read_controller_log = read_controller_log
        self.activated = None
        self.failed = False

    @classmethod
    def with_sdk65_post(cls, post, read_controller_log):
        from x2robot.sdk import ManipulatorControlMode, ManipulatorControlModeParam

        request = ManipulatorControlModeParam(mode=ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS)

        def read_stationary():
            stamp, angles, _error = post.stationary_tf(post.r)
            joints = tuple(angles[f'{side}_arm_joint{joint}']
                           for side in ('left', 'right') for joint in range(1, 7))
            lift = post.r.lift.get_lift_position(timeout=2).position
            return StationarySample(stamp, joints, lift)

        return cls(post, request, read_stationary, read_controller_log)

    def resume_after_homing(self, preconditions):
        if self.failed or self.activated is not None:
            raise RecoveryBlocked('executor already attempted recovery')

        def read_activation(start):
            self.activated = verify_joint_transition(self.read_controller_log(), start)
            return self.activated

        try:
            # Homing can leave the SDK mode unset or stale. Check the independent
            # invariants here; the full stage check is used after the mode switch.
            robot = self.post.r
            serial = robot.system.get_static_info(timeout=2).device_sn
            lift = robot.lift.get_lift_position(timeout=2).position
            if (serial != preconditions.serial or not math.isfinite(lift)
                    or abs(lift - .5) >= .002 or not self.post.check_rec()):
                raise RecoveryBlocked('live identity, lift or recorder check failed')
            return restore_after_homing(
                robot.robot_control, self.joint_request, preconditions,
                read_stationary=self.read_stationary, read_activation=read_activation,
                record=self.post.record,
            )
        except Exception:
            self.activated = None
            self.failed = True
            raise

    def grip(self, target, low, high):
        return self._run_stage(self.post.grip, target, low, high)

    def segment(self, start, goal, speed, grip_range):
        return self._run_stage(self.post.segment, start, goal, speed, grip_range)

    def _run_stage(self, action, *args):
        if self.failed or self.activated is None:
            raise RecoveryBlocked('joint position stages are locked')
        try:
            self.post.check()
            target, _start, current = latest_transition(self.read_controller_log())
            if target != 4 or current != self.activated:
                raise RecoveryBlocked('controller transition changed since verification')
            return action(*args)
        except Exception:
            self.failed = True
            raise
