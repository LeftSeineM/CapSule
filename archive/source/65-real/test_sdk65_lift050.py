from itertools import count
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from sdk65_lift050 import Blocked, Readback, SERIAL, run_once


class Lift050Test(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.owner = Mock(controller=None, session='fixture')
        self.owner.take.root = Path(temp.name)
        self.owner.take.healthy.return_value = True
        self.owner.client.system.get_static_info.return_value.device_sn = SERIAL
        self.owner.client.robot_control.homing.return_value.is_success = True
        self.owner.client.lift.set_lift_position.return_value.is_success = True
        self.site = Mock()
        self.home = (0.02,) * 12
        self.prehome = self.home[:3] + (.099,) + self.home[4:]
        self.supply([(self.prehome, .78), (self.prehome, .78), (self.home, .78), (self.home, .78),
                     (self.home, .64), (self.home, .502), (self.home, .501), (self.home, .5)])

    def supply(self, positions):
        data = iter(positions)

        def read(_client):
            pose, height = next(data)
            return Readback(time.time(), height, pose, (0.,) * 6)

        self.site.read_verified.side_effect = read

    def execute(self):
        n = count()
        with patch('sdk65_lift050.time.time', side_effect=lambda: 1000.+next(n)*.001):
            return run_once(self.owner, self.site, SimpleNamespace, wait=Mock())

    def test_only_one_native_home_and_absolute_lift(self):
        self.assertEqual(self.execute().height_m, .5)
        self.owner.client.robot_control.homing.assert_called_once_with(timeout=20.)
        self.owner.client.lift.set_lift_position.assert_called_once_with(SimpleNamespace(position=.5), timeout=6)

    def test_unverified_sweep_blocks_before_work_mode(self):
        self.site.verify_current.side_effect = Blocked('no live sweep evidence')
        with self.assertRaisesRegex(Blocked, 'no live sweep'):
            self.execute()
        self.site.enter_sdk_work_verified.assert_not_called()
        self.owner.client.lift.set_lift_position.assert_not_called()

    def test_outside_home_band_after_rpc_stops_before_descent(self):
        self.supply([(self.prehome, .78)]*3)
        with self.assertRaisesRegex(Blocked, 'home physical'):
            self.execute()
        self.owner.client.lift.set_lift_position.assert_not_called()

    def test_lift_timeout_is_not_retried(self):
        self.owner.client.lift.set_lift_position.side_effect = TimeoutError('no receipt')
        with self.assertRaises(TimeoutError):
            self.execute()
        self.owner.client.lift.set_lift_position.assert_called_once()

    def test_non_lift_drift_locks_without_retry(self):
        self.supply([(self.prehome, .78), (self.prehome, .78), (self.home, .78), (self.home, .78),
                     (self.prehome, .64)])
        with self.assertRaisesRegex(Blocked, 'non-lift axes'):
            self.execute()
        self.owner.invalidate.assert_called_once()
        self.owner.client.lift.set_lift_position.assert_called_once()
