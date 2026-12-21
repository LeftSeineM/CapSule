from dataclasses import replace
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from guarded_tower_executor import GuardedTowerExecutor, verify_joint_transition
from post_home_recovery import RecoveryBlocked, StationarySample, SwitchPreconditions


SOURCE = Path(__file__).resolve().parent


def epoch(iso_utc):
    return datetime.fromisoformat(iso_utc + '+00:00').timestamp()


class GuardedExecutorReplay(unittest.TestCase):
    def setUp(self):
        lines = (SOURCE / '65_timed_controller_manager.log').read_text().splitlines()
        self.good = [line for line in lines if line.split()[0] < '2026-12-13T04:57:00']
        self.complete = lines
        self.started = epoch('2026-12-13T04:49:35.872')
        self.mode = SimpleNamespace(name='MANIPULATOR_JOINT_POSITIONS')
        self.request = SimpleNamespace(mode=self.mode)
        self.post = Mock()
        self.post.r.system.get_static_info.return_value.device_sn = 'CONFIGURE_DEVICE_SERIAL'
        self.post.r.lift.get_lift_position.return_value.position = .5
        self.post.check_rec.return_value = True
        self.post.r.robot_control.set_manipulator_control_mode.return_value.is_success = True
        self.post.r.robot_control.get_manipulator_control_mode.return_value = self.request
        self.conditions = SwitchPreconditions('CONFIGURE_DEVICE_SERIAL', True, True, True, True, True)
        self.log = Mock(return_value=self.good)
        self.read = Mock(side_effect=[
            StationarySample(self.started - .01, (0.,) * 12, .5),
            StationarySample(self.started + .04, (0.,) * 12, .5),
        ])
        self.executor = GuardedTowerExecutor(self.post, self.request, self.read, self.log)

    def recover(self, conditions=None):
        with patch('post_home_recovery.time.time', side_effect=(self.started, self.started + .05, self.started + .06)):
            return self.executor.resume_after_homing(self.conditions if conditions is None else conditions)

    def test_actual_success_transition_enables_existing_stage(self):
        self.recover()
        self.executor.segment('start', 'goal', .1, (.76, .82))
        self.post.segment.assert_called_once_with('start', 'goal', .1, (.76, .82))

    def test_actual_later_homing_never_reuses_old_joint_confirmation(self):
        self.log.return_value = self.complete
        with self.assertRaises(RecoveryBlocked):
            verify_joint_transition(self.complete, epoch('2026-12-13T04:57:37.407'))
        with self.assertRaises(RecoveryBlocked):
            self.recover()
        with self.assertRaises(RecoveryBlocked):
            self.executor.segment('start', 'goal', .1, (.76, .82))
        self.post.segment.assert_not_called()

    def test_actual_later_homing_revokes_existing_authorization(self):
        self.recover()
        self.log.return_value = self.complete
        with self.assertRaisesRegex(RecoveryBlocked, 'transition changed'):
            self.executor.grip(.79, .76, .82)
        self.post.grip.assert_not_called()

    def test_activation_then_deactivation_of_same_arm_is_rejected(self):
        self.log.return_value = self.good + [
            '2026-12-13T04:49:35.888Z [controller_manager|evaluate_switch_result] '
            'Deactivated controllers: [ left_arm_joint_controller ]',
        ]
        with self.assertRaisesRegex(RecoveryBlocked, 'ambiguous'):
            self.recover()

    def test_mixed_controller_switch_is_rejected(self):
        self.log.return_value = [
            line.replace('right_arm_joint_controller lift_absolute_movej_controller ]',
                         'right_arm_joint_controller unrelated_controller ]')
            if 'Activated controllers:' in line else line for line in self.good
        ]
        with self.assertRaisesRegex(RecoveryBlocked, 'does not confirm'):
            self.recover()

    def test_nan_lift_prohibits_any_mode_write(self):
        self.post.r.lift.get_lift_position.return_value.position = float('nan')
        with self.assertRaisesRegex(RecoveryBlocked, 'lift'):
            self.recover()
        self.post.r.robot_control.set_manipulator_control_mode.assert_not_called()

    def test_unverified_queue_or_health_prohibits_any_mode_write(self):
        for field in ('pending_targets_excluded', 'device_health_verified'):
            with self.subTest(field=field):
                self.executor.failed = False
                with self.assertRaises(RecoveryBlocked):
                    self.recover(replace(self.conditions, **{field: False}))
        self.post.r.robot_control.set_manipulator_control_mode.assert_not_called()

    def test_segment_failure_locks_subsequent_stages(self):
        self.recover()
        self.post.segment.side_effect = RuntimeError('tracking protection')
        with self.assertRaisesRegex(RuntimeError, 'tracking protection'):
            self.executor.segment('start', 'goal', .1, (.76, .82))
        with self.assertRaisesRegex(RecoveryBlocked, 'locked'):
            self.executor.grip(.79, .76, .82)
        self.post.grip.assert_not_called()
