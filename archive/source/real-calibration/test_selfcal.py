import unittest, tempfile
from datasets import *
from maintenance import (
    Candidate,
    OfflineRegistry,
    quick_calibration_check,
    validate_calibration,
    compensate_motion,
    SN65,
    SN85,
)
from reference_board import detect
from active_calibration import select_next_best_view
from motion import fk85
from grid_study import fitmask


class Tests(unittest.TestCase):
    def test_sensor_disjoint(self):
        self.assertEqual(sum(fitmask), 27)
        self.assertEqual(sum(~fitmask), 27)
        self.assertTrue((fitmask[1:] != fitmask[:-1]).all())

    def test_noncontiguous_fisheye(self):
        u = np.arange(100.0, 260.0).reshape(-1, 4, 2)
        a = u[:, 1, :]
        self.assertFalse(a.flags.c_contiguous)
        np.testing.assert_allclose(
            rays_from_pixels(a, *lens("left"), True),
            rays_from_pixels(a.copy(), *lens("left"), True),
        )

    def test_incomplete(self):
        with self.assertRaises(ValueError):
            detect(np.zeros((480, 640, 3), np.uint8), "left")
        with self.assertRaises(ValueError):
            detect(np.zeros((480, 640, 3), np.uint8), "head")

    def test_identity(self):
        for n, sn in [("65", SN65), ("85", SN85)]:
            p = load(ROOT / ("cal" + n + "-v001.json"))
            self.assertEqual(p["robot_serial"], sn)
            self.assertEqual(digest(W / p["source"]), p["calibration_digest"])
            self.assertFalse(compensate_motion([0, 0, 1], p)["motion_authorized"])
            self.assertEqual(
                quick_calibration_check(p, dict(p, robot_serial="another")),
                "different_configuration",
            )

    def test_training_rejects(self):
        m = Candidate(SN65)
        r = dict(
            robot_serial=SN65,
            split="train",
            status="success",
            sample_id="obs1",
            load_state="empty",
            stationary_reference=True,
            healthy=True,
            synchronized=True,
            no_contact=True,
            unobstructed=True,
            requested_delta_mm=[5.0, 0, 0],
            independent_reference_delta_mm=[5.1, 0.2, 0.1],
        )
        for changes in (
            dict(healthy=False),
            dict(load_state="loaded"),
            dict(robot_serial=SN85),
            dict(split="test"),
            dict(independent_reference_delta_mm=None),
            dict(independent_reference_delta_mm=[0.22, 0.05, -4.66]),
            dict(no_contact=False),
        ):
            self.assertNotEqual(
                m.update_calibration_candidate(dict(r, **changes)), "candidate_only"
            )
            np.testing.assert_allclose(m.W, np.eye(3))
        self.assertEqual(m.update_calibration_candidate(r), "candidate_only")
        self.assertNotEqual(m.update_calibration_candidate(r), "candidate_only")

    def test_split(self):
        self.assertEqual(
            validate_calibration({"one"}, {"one"}, SN65, [1.0], [2.0]), "invalid_split"
        )
        self.assertEqual(
            validate_calibration({"one"}, {"other"}, SN65, [3.0], [2.0]), "reject"
        )
        self.assertEqual(
            load(ROOT / "maintenance_results.json")["old_extrinsics_candidate"],
            "reject",
        )

    def test_registry(self):
        with tempfile.TemporaryDirectory() as t:
            r = OfflineRegistry(t, SN65)
            d = dict(robot_serial=SN65, state="stable", verified=True, test_only=True)
            h = r.snapshot(d)
            self.assertEqual(r.rollback_calibration(h), d)
            with self.assertRaises(ValueError):
                OfflineRegistry(t, SN85).rollback_calibration(h)
            with self.assertRaises(ValueError):
                r.rollback_calibration(r.snapshot(dict(d, state="candidate")))
            (Path(t) / (h + ".json")).write_text("invalid")
            with self.assertRaises(ValueError):
                r.rollback_calibration(h)

    def test_bad_views(self):
        self.assertIsNone(select_next_best_view(np.eye(2), [dict(visible=False)]))

    def test_quarantine_and_heldout(self):
        a = load(ROOT / "motion_records.json")
        self.assertEqual(len(a), 106)
        self.assertFalse(any(r["model_training_allowed"] for r in a))
        self.assertTrue(all(r["independent_reference_delta_mm"] is None for r in a))
        for trial in load(ROOT / "maintenance_results.json")["shadow"].values():
            for r in trial["rows"]:
                self.assertNotIn(r["session"], r["train_sessions"])

    def test_85_anomaly(self):
        ref = load(S85 / "run85-20261219-045357-delta.json")
        r = next(
            x for x in load(ROOT / "motion_records.json") if x["session"] == "045357"
        )
        np.testing.assert_allclose(
            r["encoder_estimated_delta_mm"],
            next(x["delta_mm"] for x in ref["actual"] if x["name"] == "end"),
            atol=0.001,
        )

    def test_prior_session_and_white_read_only(self):
        old = load(T / "65_1219交叉测高_回执.json")
        self.assertTrue(old["recorded"]["complete"])
        self.assertTrue(old["recorded"]["all_threads_stopped"])
        a = load(ROOT / "white_check.json")
        self.assertFalse(a["motion_submitted"])
        self.assertTrue(a["recording"]["stopped"])
        self.assertNotEqual(a["recording"]["session"], old["session"])

    def test_target_exclusion_and_coverage(self):
        evidence = load(ROOT / "heldout_results.json")
        retained = [r for r in evidence["records"] if r["status"] == "retained"]
        for r in retained:
            self.assertFalse(any(k.startswith("long") for k in r["fit"]["fit"]))
        early = [r for r in retained if r["group"] < 5]
        self.assertEqual(len(early), evidence["earlier"]["counts"]["retained"])
        self.assertEqual(sum(evidence["earlier"]["counts"].values()), 129)
        self.assertTrue(any(r["after"] > 5 for r in early))

    def test_markerless_only(self):
        from markerless_station import solve_snapshot, initial_scene

        init, initial_frames = list(captures("initial"))[-1]
        reference = dict(
            session=init["session"], objects=initial_scene(init, initial_frames)
        )
        record, frames = list(captures("view1"))[-1]
        pose, report = solve_snapshot(record, frames, reference, "left", SN65)
        self.assertTrue(np.isfinite(pose.origin).all())
        self.assertLess(report["median_after"], report["median_before"])
        with self.assertRaises(ValueError):
            solve_snapshot(record, frames, reference, "left", SN85)
        with self.assertRaises(ValueError):
            solve_snapshot(
                record, dict(frames, left=frames["right"]), reference, "left", SN65
            )

    def test_quarantine_view(self):
        r = load(ROOT / "station_results.json")
        self.assertEqual(r["observations"]["view3"]["receipt"], "rejected")
        self.assertFalse(r["observations"]["view3"]["training_eligible"])
        self.assertFalse(any(a["motion_authorized"] for a in r["active_views"]))

    def test_heldout_fixture(self):
        r = load(ROOT / "bundle_results.json")["results"]
        self.assertLess(
            np.median(r["2_pnp"]["knots"]["head_error_px"]),
            np.median(r["2_fk"]["knots"]["head_error_px"]),
        )
        self.assertEqual(len(r["2_pnp"]["tips"]["head_error_px"]), 2)


if __name__ == "__main__":
    unittest.main()
