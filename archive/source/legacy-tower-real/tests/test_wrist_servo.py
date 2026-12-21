import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tower.recovery import Recovery  # noqa: E402
from tower.skills import wrist_servo as ws  # noqa: E402

CFG = ws.config(None)
P = {'recovery': {'reobserve': 2, 'servo_correct': 1, 'lift_and_retry': 1, 'regrasp': 1,
                  'reseat': 1, 'subtask_restart': 1,
                  'fallback_order': ['servo', 'open_loop', 'restart_subtask', 'safe_stop']}}


def R(side, px=0.0, dx=0.0, gap=12.0, scale=2.0, edges=(0.0, 0.0)):
    return ws.Reading(side, px, dx, dx, dx, scale, gap, 0.0, edges, False)


class TestMeasure(unittest.TestCase):
    def test_average(self):
        r, k = ws.measure('left', [1.0, 1.2], 1.1, 2.0, {'center_px': 5, 'gap_px': 10}, CFG)
        self.assertIsNone(k)
        self.assertAlmostEqual(r.dx_mm, 1.1)
        self.assertEqual(r.px, -5)
        self.assertFalse(r.disagree)

    def test_disagree_is_conservative(self):
        r, k = ws.measure('right', [1.0], 5.0, 2.0, {'center_px': 5, 'gap_px': 10}, CFG)
        self.assertIsNone(k)
        self.assertTrue(r.disagree)
        self.assertAlmostEqual(r.dx_mm, 1.0)

    def test_missing_is_unclear(self):
        self.assertEqual(ws.measure('left', [], 1.0, 2.0, {'center_px': 0, 'gap_px': 9}, CFG), (None, 'unclear'))


class TestPlan(unittest.TestCase):
    def test_close(self):
        self.assertEqual(ws.plan([R('left'), R('right')], [17, 17], [0, 0], CFG).stage, 'close')

    def test_down(self):
        st = ws.plan([R('left'), R('right')], [30, 30], [0, 0], CFG)
        self.assertEqual((st.stage, st.dz_mm), ('down', [-3.0, -3.0]))

    def test_servo_trimmed_to_gap(self):
        st = ws.plan([R('left', px=-20, dx=10, gap=8), R('right')], [30, 30], [0, 0], CFG)
        self.assertEqual(st.stage, 'servo')
        self.assertAlmostEqual(st.dx_mm[0], 1.0)
        self.assertEqual((st.dx_mm[1], st.kind), (0.0, 'gap_small'))

    def test_recover_small_gap(self):
        st = ws.plan([R('left', px=-20, gap=4), R('right', gap=10)], [30, 30], [0, 0], CFG)
        self.assertEqual((st.stage, st.dx_mm[0], st.dz_mm[0], st.kind), ('recover', -1.5, 1.5, 'gap_small'))

    def test_ambiguous_reobserves(self):
        st = ws.plan([R('left', px=-20, gap=4), R('right', gap=5)], [30, 30], [0, 0], CFG)
        self.assertEqual((st.stage, st.kind), ('reobserve', 'unclear'))

    def test_undertravel_tracker(self):
        t = ws.UndertravelTracker(CFG)
        self.assertEqual(t.update([5.5, 5.5], [0.9, 5.4]), [])
        self.assertEqual(t.update([5.5, 5.5], [0.9, 5.4]), [0])


class Env:
    def __init__(self, ratio=1.0, unclear=False):
        self.z, self.ratio, self.unclear, self.stages = [30.0, 30.0], ratio, unclear, []

    def observe(self):
        if self.unclear:
            return ws.Obs(None, 'unclear', tuple(self.z))
        return ws.Obs([R('left'), R('right')], None, tuple(self.z), (0.0, 0.0))

    def move(self, step):
        self.stages.append(step.stage)
        asked = [max(0.0, -d) for d in step.dz_mm]
        actual = [a * self.ratio for a in asked]
        for i in range(2):
            self.z[i] += step.dz_mm[i] if step.dz_mm[i] > 0 else -actual[i]
        return ws.MoveResult(True, None, asked, actual)


class TestRun(unittest.TestCase):
    def test_descends_to_ready(self):
        e = Env()
        res = ws.run(e.observe, e.move, Recovery(P, 'board_long'), CFG)
        self.assertEqual(res.status, 'ready')
        self.assertLess(max(e.z), 18)

    def test_undertravel_lifts_then_switches(self):
        e = Env(ratio=0.3)
        res = ws.run(e.observe, e.move, Recovery(P, 'board_long'), CFG)
        self.assertIn('lift', e.stages)
        self.assertEqual((res.status, res.strategy), ('switch', 'open_loop'))

    def test_unclear_switches_not_raises(self):
        e = Env(unclear=True)
        res = ws.run(e.observe, e.move, Recovery(P, 'board_long'), CFG)
        self.assertEqual(res.status, 'switch')
        self.assertEqual(e.stages, [])


if __name__ == '__main__':
    unittest.main()
