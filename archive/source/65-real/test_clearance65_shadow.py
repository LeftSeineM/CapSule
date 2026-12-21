"""Synthetic geometry checks plus archived 65 replay. Run from the workspace root."""

import unittest
from dataclasses import replace
import numpy as np
import json
from clearance65_shadow import (
    audit,
    Box,
    Evidence,
    Stamp,
    FRAME,
    SERIAL,
    compare_screen,
    inspect_box,
    robot_cloud,
    excursion,
)
from clearance65_replay import arm_models, load, S, run


class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arms = arm_models()
        r = load(S / "v020_live/rise_proof.json")["request"]
        cls.q = np.asarray(r["command"]["path"])[:1]
        cls.g = np.array([r["expected"]["grips"]])
        cls.s = Stamp(SERIAL, "test", FRAME, 100.0, "camera", 0.0)
        cls.e = Evidence(
            SERIAL, "test", 100.0, 0.5, cls.s, cls.s, True, "empty", cls.q[0], cls.g[0]
        )
        cls.obj = Box("block", [0.75, 0, 0.8], np.eye(3), [0.04, 0.04, 0.04], cls.s)

    def check(self, boxes=(), e=None, q=None, g=None, **kwargs):
        r = audit(
            self.arms,
            self.q if q is None else q,
            self.g if g is None else g,
            0.75,
            boxes,
            self.e if e is None else e,
            **kwargs
        )
        self.assertIs(r["authorized_motion"], False)
        json.dumps(r, allow_nan=False)
        return r

    def test_baseline(self):
        self.assertEqual(self.check([self.obj])["status"], "no_flag_in_model")

    def test_metadata(self):
        for changes in [
            dict(serial="85"),
            dict(calibration="other"),
            dict(frame="camera"),
            dict(time_s=99.0),
            dict(time_s=101.0),
            dict(bound_mm=None),
            dict(bound_mm=-1.0),
            dict(bound_mm=np.nan),
        ]:
            with self.subTest(**changes):
                b = replace(self.obj, stamp=replace(self.s, **changes))
                self.assertEqual(self.check([b])["status"], "review")

    def test_unregistered_objects(self):
        scene = dict(
            floor=0.75,
            objects={"a": dict(axis=[1, 0], center=[0.75, 0], dims=[0.04] * 3, support_z=0.78)},
        )
        for stamps in ({}, {"a": self.s}):
            original = dict(conflicts=["a"])
            r = compare_screen(self.arms, self.q, self.g, scene, original, self.e, stamps)
            self.assertFalse(r["authorized_motion"])
            self.assertEqual(r["status"], "review")
            self.assertEqual(original, dict(conflicts=["a"]))
            if stamps:
                self.assertEqual(r["primary_conflicts"], ["a"])
                self.assertTrue(r["samples"])

    def test_start_and_unknown(self):
        for change in [
            dict(start_q=self.q[0] + 0.01),
            dict(start_grips=[0.0, 0.0]),
            dict(holding="left"),
            dict(holding="unknown"),
            dict(complete=False),
        ]:
            self.assertEqual(self.check(e=replace(self.e, **change))["status"], "review")

    def test_bad_input(self):
        for b in [
            replace(self.obj, dims=[0, 1, 1]),
            replace(self.obj, axes=-np.eye(3)),
            replace(self.obj, center=[1, 2, np.nan]),
        ]:
            self.assertFalse(self.check([b])["samples"])
        self.assertFalse(self.check(q=self.q * np.nan)["samples"])
        self.assertFalse(self.check([self.obj, self.obj])["samples"])

    def test_multi_source(self):
        for change in [dict(center=[0.80, 0, 0.8]), dict(dims=[0.06, 0.04, 0.04])]:
            second = replace(self.obj, stamp=replace(self.s, source="wrist"), **change)
            r = self.check([self.obj, second])
            self.assertIn("unresolved_sources:block", r["findings"])
            self.assertEqual(len(r["profiles"]), 4)

    def test_edge_crossing_and_signed_vertex(self):
        geo = (np.zeros(3), np.eye(3), np.ones(3) * 0.01)

        def inspect(vertices):
            return inspect_box(np.array(vertices), np.array([0]), ["edge"], geo)

        r = inspect([[-0.03, 0, 0], [0.03, 0, 0]])
        self.assertGreater(r["vertex_mm"], 0)
        self.assertLessEqual(r["envelope_mm"], 0)
        self.assertAlmostEqual(inspect([[0, 0, 0]])["vertex_mm"], -10)
        self.assertAlmostEqual(inspect([[0.013, 0.014, 0]])["vertex_mm"], 5)

    def test_uncertainty(self):
        r = self.check([replace(self.obj, stamp=replace(self.s, bound_mm=1000.0))])
        self.assertTrue(any(f.startswith("object_margin:") for f in r["findings"]))
        self.assertLess(r["samples"][0]["objects"][0]["lower_mm"], 0)

    def test_payload(self):
        arm = self.arms[0]
        mat, _ = arm.fk(self.q[0, 0], self.g[0, 0])
        # Synthetic rigid offset brings payload bottom below the test plane.
        p = mat[:3, :3].T @ (np.array([0.71, 0.31, 0.75]) - mat[:3, 3])
        payload = Box(
            "held", p, mat[:3, :3].T, [0.05, 0.05, 0.05], replace(self.s, frame=arm.flange)
        )
        r = self.check(e=replace(self.e, holding="left", payload=payload))
        self.assertIn("table_margin:left", r["findings"])
        self.assertEqual(r["samples"][0]["table"][0]["link"], "payload")

    def test_interval(self):
        g = np.vstack([self.g, self.g - [0.3, 0]])
        q = np.vstack([self.q, self.q])
        self.assertGreater(len(self.check(q=q, g=g)["samples"]), 2)
        self.assertFalse(self.check(q=q, g=g, max_samples=2)["samples"])
        rng = np.random.default_rng(1912)
        for i, arm in enumerate(self.arms):
            for _ in range(10):
                dq = rng.normal(0, 0.04, 6)
                dg = rng.normal(0, 0.1)
                c = robot_cloud(arm, q[0, i], g[0, i], None)[0]
                d = robot_cloud(arm, q[0, i] + dq, g[0, i] + dg, None)[0]
                self.assertLessEqual(
                    np.linalg.norm(d - c, axis=1).max() * 1000, excursion(arm, dq, dg)
                )

    def test_archive(self):
        cases = run()
        r = cases["v019_center2"]
        self.assertLess(r["minimum"]["vertex_mm"], 6)
        self.assertEqual(r["legacy_plan_first_post_only"], [])
        self.assertEqual(r["legacy_end_first_post_only"], ["first_post"])
        self.assertIn("unresolved_sources:first_post", cases["v020_rise"]["findings"])
        self.assertIn("holding_or_payload_unknown", cases["v020_carry"]["findings"])
        self.assertEqual(cases["v021_preseat"]["readback_end"]["link"], "payload")
        self.assertAlmostEqual(
            cases["v021_preseat"]["gap_change_minus_fk_dz_mm"], -23.469, places=2
        )
        self.assertIn("unknown_bound:payload", cases["v021_preseat"]["findings"])
        self.assertTrue(all(not c["authorized_motion"] for c in cases.values()))


if __name__ == "__main__":
    unittest.main(verbosity=2)
