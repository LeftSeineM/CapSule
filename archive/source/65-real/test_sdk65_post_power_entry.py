import unittest
from unittest.mock import Mock

from sdk65_post_power_entry import inspect_or_trial


class PostPowerEntry(unittest.TestCase):
    def test_high_boot_height_keeps_owner_read_only(self):
        for lift in (.78, float('nan')):
            with self.subTest(lift=lift):
                owner = Mock()
                run = Mock()
                got = inspect_or_trial(owner, 'boot-only', lambda _: {'lift_m': lift}, Mock(),
                                       site=object(), read_controller_log=Mock(), run_trial=run, wait=Mock())
                self.assertIsNone(got)
                run.assert_not_called()
                owner.finish.assert_called_once_with('boot-only')

    def test_matching_height_alone_does_not_enter_trial(self):
        owner = Mock()
        run = Mock()
        inspect_or_trial(owner, 'boot-only', lambda _: {'lift_m': .5}, Mock(), run_trial=run, wait=Mock())
        run.assert_not_called()
        owner.finish.assert_called_once_with('boot-only')

    def test_reviewed_in_process_adapter_uses_same_client_and_take(self):
        owner, site, log, run = Mock(), object(), Mock(), Mock(return_value='fake-result')
        got = inspect_or_trial(owner, 'test-only', lambda _: {'lift_m': .5}, Mock(),
                               site=site, read_controller_log=log, run_trial=run, wait=Mock())
        self.assertEqual(got, 'fake-result')
        owner.start.assert_called_once_with('test-only')
        run.assert_called_once_with(owner, site, log)
        owner.finish.assert_not_called()
