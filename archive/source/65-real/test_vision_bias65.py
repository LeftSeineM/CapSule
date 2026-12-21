"""No device I/O. The positive fixture supplies synthetic station checks, never live proof."""

import unittest, json, zipfile, sys
import numpy as np
from pathlib import Path
from copy import deepcopy
from unittest.mock import patch, Mock
from recheck_bias65 import HERE, read, load
from vision_bias65 import WristRegistration, validate_frame, SERIAL, height_evidence
from tower_cycle import TowerCycle, revision
from tower_offline import COMMON
from tower_support import decode_depth
from height_scale65 import correct
from robot import fk
from test_tower_cycle import bases


class HeightEvidenceTests(unittest.TestCase):
    def setUp(self):
        self.ref = dict(center=[0.53, -0.01, 0.771], end_top_m=[0.771, 0.771])

    def shift(self, mm, ends=(0.0, 0.0), strip=0.0):
        now = dict(
            center=[0.53, -0.01, 0.771 + mm / 1000],
            end_top_m=[0.771 + t / 1000 for t in ends],
        )
        return height_evidence(self.ref, now, 0.771, 0.771 + strip / 1000)

    def test_normal_range_unchanged(self):
        for mm in (-3.0, 0.0, 3.0):
            self.assertEqual(self.shift(mm)["mode"], "normal")

    def test_both_sides_of_conditional_band(self):
        for mm in (-5.0, -4.0, 3.1, 5.0):
            self.assertEqual(self.shift(mm)["mode"], "three_region_recheck")

    def test_over_band(self):
        for mm in (-5.01, 5.01, np.nan):
            with self.assertRaises(ValueError):
                self.shift(mm)

    def test_motion_or_tilt_is_not_noise(self):
        for ends, strip in [
            ((4, 4), 4),
            ((3.1, 0), 0),
            ((0, 3.1), 0),
            ((0, 0), 3.1),
            ((0, 0), np.nan),
            ((0, np.nan), 0),
        ]:
            with self.assertRaises(ValueError):
                self.shift(4.0, ends, strip)

    def test_requires_two_strip_readings(self):
        with self.assertRaisesRegex(ValueError, "height_strip_missing"):
            height_evidence(self.ref, dict(self.ref, center=[0.53, -0.01, 0.775]))


class VisualTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.idx = read("65_纠偏_帧索引.json")
        with zipfile.ZipFile(HERE / "65_定位_复现.zip") as z:
            rows = json.loads(z.read("eval.json"))
            refs = json.loads(z.read("refs.json"))
            cls.ref = refs[4]["board"]
            cls.args = [
                load(z, r, cls.idx, refs)
                for r in rows
                if r["id"] in ("tempo-24a2935b", "tempo-eaba0606", "tempo-711c89cb")
            ]
        assert len(cls.args) == 3

    def setUp(self):
        self.reg = WristRegistration()
        self.a, self.b, self.c = deepcopy(self.args)

    def score(self, d):
        return self.reg.review(*d, archive=True)

    def prime(self):
        self.assertEqual(self.score(self.a)["status"], "anchor_only")

    def test_candidate_only(self):
        self.prime()
        original = deepcopy(self.b[5]["measurements"])
        r = self.score(self.b)
        self.assertEqual(r["status"], "lateral_candidate")
        self.assertFalse(r["motion_authorized"])
        self.assertIsNone(r["absolute_height_mm"])
        self.assertEqual(r["review"]["action"], "align")
        self.assertEqual(r["review"]["arms"]["left"]["action"], "aligned")
        for s in ("left", "right"):
            for k in ("source", "target"):
                np.testing.assert_equal(
                    self.b[5]["measurements"][s][k]["center"], original[s][k]["center"]
                )
        self.assertLess(max(map(abs, r["corrected_mm"])), 1.0)

    def test_never_rescue_close(self):
        self.prime()
        self.score(self.b)
        v = self.score(self.c)
        self.assertNotIn("review", v)
        self.assertFalse(v["motion_authorized"])

    def test_contact(self):
        self.prime()
        self.b[4]["left"]["contact"]["status"] = "adjust"
        self.assertEqual(self.score(self.b)["status"], "observe")
        self.assertIsNone(self.reg.anchor)

    def test_session(self):
        self.prime()
        self.b[2]["session"] = "changed"
        self.assertEqual(self.score(self.b)["reason"], "wrong_session")

    def test_wrong_device(self):
        self.prime()
        self.b[0]["serial"] = "wrong"
        self.assertEqual(self.score(self.b)["reason"], "identity_or_calibration")

    def test_flip(self):
        self.prime()
        self.b[3]["left"], self.b[3]["right"] = self.b[3]["right"], self.b[3]["left"]
        self.assertEqual(self.score(self.b)["reason"], "wrong_image")

    def test_repeated(self):
        self.prime()
        self.assertEqual(self.score(self.a)["reason"], "repeated_frame")

    def test_skew(self):
        self.prime()
        self.b[2]["frames"]["head"]["stamp_s"] -= 0.4
        self.assertEqual(self.score(self.b)["reason"], "unsynced")

    def test_not_live(self):
        with self.assertRaisesRegex(ValueError, "wrong_source"):
            validate_frame(self.b[0], self.b[2], self.b[3])
        ctx = dict(self.b[0], source="sdk")
        with self.assertRaisesRegex(ValueError, "expired"):
            validate_frame(ctx, self.b[2], self.b[3])

    def test_anchor_expires(self):
        self.prime()
        for m in self.b[2]["frames"].values():
            m["stamp_s"] += 140
        self.assertEqual(self.score(self.b)["status"], "anchor_only")

    def test_version(self):
        self.prime()
        self.b[1]["scene_version"] += 1
        self.assertEqual(self.score(self.b)["status"], "anchor_only")

    def test_moved_board(self):
        self.prime()
        self.b[5]["head"]["surface"]["center"][0] += 0.012
        self.assertEqual(self.score(self.b)["reason"], "scene_moved")

    def test_z_noise_stays_out_of_ik(self):
        self.a[5]["head"]["surface"]["end_top_m"] = [0.771, 0.771]
        self.b[5]["head"]["surface"]["end_top_m"] = [0.771, 0.771]
        self.prime()
        self.b[5]["head"]["surface"]["center"][2] += 0.004
        result = self.score(self.b)
        self.assertEqual(result["height_check"]["mode"], "three_region_recheck")
        self.assertIsNone(result["absolute_height_mm"])
        self.assertFalse(result["motion_authorized"])
        self.assertEqual(result["review"]["action"], "align")
        for hand in result["review"]["arms"].values():
            self.assertEqual(hand["delta_mm"][2], 0)

    def test_real_change_drops_anchor(self):
        self.prime()
        h = self.b[5]["head"]
        h["surface"]["center"][2] += 0.004
        h["surface"]["end_top_m"] = [z + 0.004 for z in h["surface"]["end_top_m"]]
        h["plane_m"] += 0.004
        result = self.score(self.b)
        self.assertEqual(result["status"], "observe")
        self.assertNotIn("review", result)
        self.assertIsNone(self.reg.anchor)

    def test_unseen_end(self):
        self.prime()
        for v in self.b[5]["measurements"].values():
            v["end_mm"] = None
        self.assertEqual(self.score(self.b)["reason"], "end_conflict")

    def test_excess_rotation(self):
        self.prime()
        self.b[5]["measurements"]["right"]["target"]["axis"] = [0.0, 1.0]
        self.assertEqual(self.score(self.b)["reason"], "yaw_conflict")

    def test_no_depth_label(self):
        self.prime()
        self.b[5]["head"]["surface"]["status"] = "unseen"
        self.assertEqual(self.score(self.b)["status"], "observe")

    def test_height_wrong_arm_or_data(self):
        self.assertEqual(
            correct("left", [], serial="wrong", session="test")["status"], "observe"
        )
        self.assertIsNone(
            correct("right", [], serial=SERIAL, session="test")["absolute_height_mm"]
        )

    def make_cycle(self):
        context = dict(self.a[0], skill_version=revision())
        parts = bases()
        parts["base_board"] = self.ref.copy()
        c = TowerCycle(context, parts)
        c.plan.phase = "align"
        self.addCleanup(c.close)
        return c

    def facts(self, r):
        ctx, b, pk, raw, meas, _, top = r
        return dict(
            dict.fromkeys(COMMON, True),
            registration_packet=pk,
            unloaded_clear=True,
            q=pk["state"]["q"],
            wrist_measurements=meas,
            align_frames=raw,
            align_joints=pk["state"]["positions"],
        )

    def review(self, c, r, **kw):
        f = self.facts(r)
        f.update(kw)
        return c.local_review(c.plan.queue[0], "align", f, decode_depth(r[3]["depth"]))

    def test_cycle(self):
        c = self.make_cycle()
        self.assertEqual(self.review(c, self.a)["action"], "observe")
        x = self.review(c, self.b)
        self.assertEqual(x["action"], "align")
        p = x["proposal"]
        self.assertTrue(p["needs_path_check"])
        np.testing.assert_allclose(p["start"][0], p["end"][0])
        delta = (fk(1, p["end"][1])[0] - fk(1, p["start"][1])[0]) * 1000
        self.assertLess(abs(delta[2]), 0.1)
        self.assertTrue(0 < delta[0] < 12)
        self.assertNotEqual(self.review(c, self.c)["action"], "aligned")
        with self.assertRaisesRegex(RuntimeError, "archive"):
            c.dispatch(None, {}, None)

    def test_cycle_veto(self):
        c = self.make_cycle()
        self.review(c, self.a)
        v = self.review(c, self.b, unloaded_clear=False)
        self.assertNotIn("proposal", v)
        self.assertIsNone(c.registration65)

    def test_cycle_no_motion(self):
        for k in COMMON:
            c = self.make_cycle()
            self.review(c, self.a)
            v = self.review(c, self.b, **{k: False})
            self.assertNotIn("proposal", v)

    def test_old_path(self):
        c = self.make_cycle()
        self.assertNotIn("proposal", self.review(c, self.b, registration_packet=None))

    def test_mock_station_refuses_a_candidate_without_path_evidence(self):
        # Simulate two observation callbacks and reject the resulting package.
        # No network, emitter, gripper, motion or SDK client is used here.
        import base64

        c = self.make_cycle()
        c.context["source"] = "sdk"
        c.last_move = c.binding()
        c.last_receipt = dict(ok=True, outcome="settled")
        c.phase_package = dict(binding=c.binding(), command=dict(side="both"))
        robot = Mock(session=c.context["session"])
        robot.status.return_value = dict(
            serial=SERIAL,
            session=robot.session,
            busy=False,
            closed=False,
            recording=dict(healthy=True),
        )
        robot.state_payload.return_value = self.b[2]["state"]
        clock = [0.0]

        def snapshot(row):
            packet = deepcopy(row[2])
            for key, meta in packet["frames"].items():
                meta["base64"] = base64.b64encode(row[3][key]).decode()
            clock[0] = max(m["stamp_s"] for m in packet["frames"].values()) + 0.02
            return packet

        measure = Mock(
            return_value=dict(dict.fromkeys(COMMON, True), unloaded_clear=True)
        )
        validate = Mock(
            return_value=dict(device_ready=True, scene_matches=True, segments={})
        )
        with patch("vision_bias65.time", side_effect=lambda: clock[0]), patch(
            "tower_cycle.tower_handoff.emit"
        ):
            # Seed the first observation independently, as if at the earlier waypoint.
            seed = self.facts(self.a)
            seed["registration_packet"] = snapshot(self.a)
            self.assertEqual(
                c.local_review(
                    c.plan.queue[0], "align", seed, decode_depth(self.a[3]["depth"])
                )["action"],
                "observe",
            )
            robot.observe.return_value = snapshot(self.b)
            with self.assertRaisesRegex(ValueError, "refresh motion review"):
                c.run_station(robot, Mock(), validate, measure, 6)
        validate.assert_called_once()
        self.assertEqual(validate.call_args.args[2]["kind"], "segment")
        robot.execute.assert_not_called()


if __name__ == "__main__":
    unittest.main()
