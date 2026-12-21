from dataclasses import replace
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from post_home_recovery import (
    ControllerActivation, RecoveryBlocked, StationarySample,
    SwitchPreconditions, restore_after_homing,
)


class PostHomeRecoveryTest(unittest.TestCase):
    def setUp(self):
        self.mode = SimpleNamespace(name='MANIPULATOR_JOINT_POSITIONS')
        self.request = SimpleNamespace(mode=self.mode)
        self.robot = Mock()
        self.robot.set_manipulator_control_mode.return_value = SimpleNamespace(is_success=True)
        self.robot.get_manipulator_control_mode.return_value = self.request
        self.preconditions = SwitchPreconditions('CONFIGURE_DEVICE_SERIAL', True, True, True, True, True)
        self.read = Mock(side_effect=lambda: StationarySample(time.time(), (0.,) * 12, .5))
        self.activation = Mock(side_effect=lambda switched: ControllerActivation(
            switched, frozenset({'left_arm_joint_controller', 'right_arm_joint_controller'}),
            frozenset({'dual_arm_joint_trajectory_controller'}),
        ))
        self.record = Mock()

    def restore(self):
        return restore_after_homing(
            self.robot, self.request, self.preconditions, read_stationary=self.read,
            read_activation=self.activation, record=self.record,
        )

    def test_same_reported_mode_still_requires_explicit_switch(self):
        self.assertEqual(self.restore().angles, (0.,) * 12)
        self.robot.set_manipulator_control_mode.assert_called_once_with(self.request, timeout=4)

    def test_missing_queue_evidence_blocks_before_switch(self):
        self.preconditions = replace(self.preconditions, pending_targets_excluded=False)
        with self.assertRaisesRegex(RecoveryBlocked, 'previous targets'):
            self.restore()
        self.robot.set_manipulator_control_mode.assert_not_called()

    def test_stale_stationary_readback_blocks_before_switch(self):
        self.read.side_effect = lambda: StationarySample(time.time() - 1., (0.,) * 12, .5)
        with self.assertRaisesRegex(RecoveryBlocked, 'fresh home'):
            self.restore()
        self.robot.set_manipulator_control_mode.assert_not_called()

    def test_other_mode_blocks_before_switch(self):
        self.request = SimpleNamespace(mode=SimpleNamespace(name='MANIPULATOR_END_POSE'))
        with self.assertRaisesRegex(RecoveryBlocked, 'only the SDK joint position mode'):
            self.restore()
        self.robot.set_manipulator_control_mode.assert_not_called()

    def test_successful_rpc_with_homing_controller_still_active(self):
        self.activation.side_effect = lambda switched: ControllerActivation(
            switched, frozenset({'dual_arm_joint_trajectory_controller'}), frozenset(),
        )
        with self.assertRaisesRegex(RecoveryBlocked, 'no fresh activation'):
            self.restore()
        self.robot.set_manipulator_control_mode.assert_called_once()

    def test_prior_success_log_does_not_authorize_current_switch(self):
        valid = self.activation.side_effect
        self.activation.side_effect = lambda switched: replace(valid(switched), wall_s=switched - 30.)
        with self.assertRaisesRegex(RecoveryBlocked, 'no fresh activation'):
            self.restore()

    def test_unexpected_position_change_blocks_motion_authorization(self):
        samples = iter(((0.,) * 12, (.010,) + (0.,) * 11))
        self.read.side_effect = lambda: StationarySample(time.time(), next(samples), .5)
        with self.assertRaisesRegex(RecoveryBlocked, 'unexpected joint change'):
            self.restore()
        self.robot.set_manipulator_control_mode.assert_called_once()

    def test_failed_rpc_is_not_retried(self):
        self.robot.set_manipulator_control_mode.side_effect = TimeoutError('mode RPC timeout')
        with self.assertRaisesRegex(TimeoutError, 'mode RPC timeout'):
            self.restore()
        self.robot.set_manipulator_control_mode.assert_called_once()
        self.activation.assert_not_called()


if __name__ == '__main__':
    unittest.main()
