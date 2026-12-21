from dataclasses import replace
from itertools import count
import time
import unittest
from unittest.mock import Mock, patch

from sdk65_empty_078 import Blocked, ReviewedPose, ReviewedTrial, run_once


class Empty078Test(unittest.TestCase):
    def setUp(self):
        self.owner = Mock(session='fixture', expected=('new-boot',))
        self.owner.take.healthy.return_value = True
        self.owner.client.robot_control.homing.return_value.is_success = True
        self.site = Mock()
        self.adapter = Mock()
        self.adapter.vendor_transfer_ready_verified.return_value = True
        self.adapter.reviewed_joint_limits.return_value = ((-2., 0., -2., -2., -2., -2.) * 2,
                                                            (2., 2., 0., 2., 2., 2.) * 2)
        self.origin = (0., .002, -.022, .09, 0., 0.) * 2
        self.home = (0., .002, -.020, 0., 0., 0.) * 2
        self.ready = (0., .036, -.036, 0., 0., 0.) * 2
        self.goal = self.ready[:3] + (.05,) + self.ready[4:]
        self.pending = iter((self.origin, self.home, self.goal, self.ready))

        def read(_client):
            return ReviewedPose(next(self.pending), .78, time.time())

        self.site.read_stationary.side_effect = read
        self.adapter.enter_reviewed_ready.side_effect = lambda *_: ReviewedPose(self.ready, .78, time.time())
        self.site.review.side_effect = lambda _owner, phase, _current: ReviewedTrial(
            'fixture', ('new-boot',), phase, time.time()+10, 'a'*64, 'b'*64, 'c'*64,
            self.origin if phase == 'home' else self.ready, self.goal)

    def exercise(self):
        steps = count()
        with patch('sdk65_empty_078.time.time', side_effect=lambda: 1000. + next(steps) * .001):
            run_once(self.owner, self.site, self.adapter, Mock())

    def test_simulated_fourth_axis_round_trip(self):
        self.exercise()
        self.owner.client.robot_control.homing.assert_called_once_with(timeout=20.)
        self.assertEqual(self.adapter.segment_078.call_count, 2)
        self.owner.end_binding.assert_called_once()

    def test_missing_native_transfer_blocks_even_homing(self):
        self.adapter.vendor_transfer_ready_verified.return_value = False
        with self.assertRaisesRegex(Blocked, 'no vendor-approved'):
            self.exercise()
        self.owner.client.robot_control.homing.assert_not_called()

    def test_native_home_cannot_be_used_as_trial_ready(self):
        self.ready = self.home
        with self.assertRaisesRegex(Blocked, 'whole-arm margin'):
            self.exercise()
        self.owner.client.robot_control.homing.assert_not_called()

    def test_wrong_height_blocks_before_any_write(self):
        self.site.read_stationary.side_effect = lambda _: ReviewedPose(self.origin, .5, time.time())
        with self.assertRaisesRegex(Blocked, 'wrong lift'):
            self.exercise()
        self.owner.client.robot_control.homing.assert_not_called()

    def test_stale_generation_rejected(self):
        make = self.site.review.side_effect
        self.site.review.side_effect = lambda *args: replace(make(*args), generation=('old-boot',))
        with self.assertRaisesRegex(Blocked, 'not current'):
            self.exercise()
        self.owner.client.robot_control.homing.assert_not_called()

    def test_no_follow_does_not_send_return(self):
        self.pending = iter((self.origin, self.home, self.ready))
        with self.assertRaisesRegex(Blocked, 'endpoint did not follow'):
            self.exercise()
        self.adapter.segment_078.assert_called_once()
        self.owner.invalidate.assert_called_once()

    def test_sdk_homing_timeout_is_not_retried(self):
        self.owner.client.robot_control.homing.side_effect = TimeoutError('no reply')
        with self.assertRaises(TimeoutError):
            self.exercise()
        self.owner.client.robot_control.homing.assert_called_once()
        self.adapter.segment_078.assert_not_called()


if __name__ == '__main__':
    unittest.main()
