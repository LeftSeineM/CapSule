from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parents[1]
sys.path[:0] = [
    str(WORKSPACE / ".tmp/cap_cv"),
    str(WORKSPACE / "成果展示/Isaac_EX001搭塔"),
]
import unittest
from dataclasses import replace
import cv2
import numpy as np
from cross_height65 import TipView, Pose, cross_measure, checked_stationary


class StepTests(unittest.TestCase):
    def setUp(self):
        self.surface = np.array([0.0, 0.0, 0.76])
        self.normal = np.array([0.0, 0.0, 1.0])
        pts = np.array([[0.58, -0.11, 0.795], [0.67, -0.11, 0.800]])
        eyeL = np.array([0.58, 0.19, 0.94])
        eyeH = np.array([0.176, 0.0, 1.363])
        views = []
        for eye, model, d in [(eyeH, False, np.zeros(5)), (eyeL, True, np.zeros(4))]:
            z = pts.mean(0) - eye
            z /= np.linalg.norm(z)
            x = np.cross([0.0, 0.0, 1.0], z)
            x /= np.linalg.norm(x)
            r = np.stack([x, np.cross(z, x), z], axis=1)
            K = np.array([[340.0, 0.0, 320.0], [0.0, 340.0, 240.0], [0.0, 0.0, 1.0]])
            cv = cv2.fisheye.projectPoints if model else cv2.projectPoints
            u = cv(((pts - eye) @ r).reshape(-1, 1, 3), np.zeros(3), np.zeros(3), K, d)[
                0
            ].reshape(2, 2)
            views.append(
                TipView(
                    Pose(eye, r),
                    K,
                    d,
                    model,
                    640,
                    480,
                    dict(zip(("inner", "outer"), u)),
                    0.8,
                )
            )
        self.a, self.b = views

    def score(self, a=None, b=None, **kwargs):
        args = dict(
            calibrated_bound_m=0.002,
            plane_bound_m=0.001,
            verified_landmark_ids=True,
            stamp_gap_s=0.05,
        )
        args.update(kwargs)
        return cross_measure(
            a or self.a, b or self.b, self.surface, self.normal, **args
        )

    def test_known_35_40_mm_gaps(self):
        res = self.score()
        self.assertEqual(res["status"], "measured_interval")
        np.testing.assert_allclose(res["distances_m"], [0.035, 0.04], atol=1e-8)
        self.assertTrue(
            all(lo <= m <= hi for (lo, hi), m in zip(res["interval_m"], [0.035, 0.04]))
        )
        self.assertFalse(res["descent_authorized"] or res["closure_authorized"])

    def test_missing_absolute_bound(self):
        self.assertEqual(self.score(calibrated_bound_m=None)["status"], "estimated")
        self.assertIsNone(self.score(calibrated_bound_m=None)["interval_m"])

    def test_sync_and_correspondence(self):
        for checks in (dict(stamp_gap_s=0.3), dict(verified_landmark_ids=False)):
            self.assertEqual(self.score(**checks)["status"], "observe")

    def test_bad_projection(self):
        a = self.a
        for px in ({"inner": [1, 2], "outer": [38, 40]}, {"inner": [180, 200]}):
            self.assertEqual(self.score(replace(a, pixels=px))["status"], "observe")

    def test_no_baseline(self):
        self.assertEqual(self.score(b=self.a)["status"], "observe")

    def test_fixed_right(self):
        a = dict(
            q=[0.0] * 12,
            grips=[0.76, 0.76],
            lift_m=0.5,
            head_pitch_rad=0.18,
            head_yaw_rad=0.0,
        )
        b = dict(a, q=[0.1] * 6 + [0.0] * 6)
        checked_stationary(a, b, "right")
        with self.assertRaises(ValueError):
            checked_stationary(a, b, "left")
        with self.assertRaises(ValueError):
            checked_stationary(a, dict(b, grips=[0.76, 0.78]), "right")
        with self.assertRaises(ValueError):
            checked_stationary(a, dict(b, lift_m=0.505), "right")


if __name__ == "__main__":
    unittest.main()
