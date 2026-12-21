import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tower.recovery import DeviceStop, Recovery, RETRY, SWITCH, RESTART, SAFE_STOP  # noqa: E402

P = {'recovery': {'reobserve': 2, 'servo_correct': 1, 'lift_and_retry': 1, 'regrasp': 1,
                  'reseat': 1, 'subtask_restart': 1,
                  'fallback_order': ['servo', 'open_loop', 'restart_subtask', 'safe_stop']}}


class TestRecovery(unittest.TestCase):
    def test_devicestop_whitelist(self):
        self.assertEqual(DeviceStop('estop').reason, 'estop')
        with self.assertRaises(ValueError):
            DeviceStop('gap_small')

    def test_retry_within_budget(self):
        r = Recovery(P, 'board_long')
        self.assertEqual(r.on_deviation('unclear').action, RETRY)
        self.assertEqual(r.on_deviation('unclear').action, RETRY)

    def test_full_fallback_chain_never_raises(self):
        r = Recovery(P, 'board_long')
        seq = [r.on_deviation('gap_small').action for _ in range(8)]
        # servo: retry, switch->open_loop, retry, restart(->servo), retry, switch, retry, safe_stop
        self.assertEqual(seq, [RETRY, SWITCH, RETRY, RESTART, RETRY, SWITCH, RETRY, SAFE_STOP])
        self.assertEqual(r.on_deviation('grasp_miss').action, SAFE_STOP)

    def test_success_resets_counters(self):
        r = Recovery(P, 'x')
        r.on_deviation('gap_small'); r.on_success()
        self.assertEqual(r.on_deviation('gap_small').action, RETRY)
        self.assertEqual(r.strategy, 'servo')

    def test_decision_log(self):
        with tempfile.TemporaryDirectory() as d:
            r = Recovery(P, 'x', Path(d))
            r.on_deviation('undertravel', planned_mm=5.5, actual_mm=0.92)
            rec = json.loads((Path(d) / 'decisions.jsonl').read_text(encoding='utf-8'))
            self.assertEqual(rec['kind'], 'undertravel')
            self.assertEqual(rec['detail']['actual_mm'], 0.92)


if __name__ == '__main__':
    unittest.main()
