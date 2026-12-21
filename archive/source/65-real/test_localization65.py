"""Pure local regression and rejection cases, using no transport."""

import unittest
import sys
from pathlib import Path
import json, zipfile
import numpy as np
from replay_localization65 import load_sample, positions, HERE
from board65 import (
    BoardSession,
    validate_packet,
    check_hashes,
    validate_joints,
    validate_surface,
    registered,
    bind,
    local_features,
    assess,
    SERIAL,
    CAL_SHA,
)
from localize65 import Pose, triangulate, fit_plane, solve_local_pose, rays_from_pixels


class Geometry(unittest.TestCase):
    def setUp(self):
        self.a = Pose([0, 0, 0], np.eye(3))
        self.b = Pose([0.2, 0, 0], np.eye(3))

    def test_plane(self):
        p = self.a.plane([[0.5, 0.1, 1]], [0, 0, 1], [0, 0, 2])
        np.testing.assert_allclose(p, [[1, 0.2, 2]])
        for r in [[[0, 0, -1]], [[1, 0, 0]], [[0, 0, 0]], [[0, np.nan, 1]]]:
            with self.assertRaises(ValueError):
                self.a.plane(r, [0, 0, 1], [0, 0, 2])

    def test_camera(self):
        for rot in (np.diag([-1, 1, 1]), np.ones((3, 3))):
            with self.assertRaises(ValueError):
                Pose([0, 0, 0], rot)
        with self.assertRaises(ValueError):
            rays_from_pixels([[1, 1]], np.zeros((3, 3)), np.zeros(4), True)

    def test_triangulation(self):
        pts, ok, *_ = triangulate(
            self.a,
            [[0, 0, 1]] * 4,
            self.b,
            [[-0.2, 0, 1], [0, 0, 1], [0.2, 0, 1], [-0.2, 0.1, 1]],
        )
        self.assertEqual(ok.tolist(), [True, False, False, False])
        np.testing.assert_allclose(pts[0], [0, 0, 1], atol=1e-9)
        self.assertTrue(np.isnan(pts[1:]).all())

    def test_bad_pnp(self):
        with self.assertRaises(ValueError):
            solve_local_pose(np.ones((20, 3)), np.ones((20, 3)), self.a)
        with self.assertRaises(ValueError):
            solve_local_pose(np.ones((20, 3)), np.full((20, 3), np.nan), self.a)

    def test_depth(self):
        K = [[160, 0, 60], [0, 160, 60], [0, 0, 1]]
        with self.assertRaises(ValueError):
            fit_plane(np.zeros((120, 120), np.uint16), K, self.a, [0, 0, 1])
        dep = np.full((120, 120), 1000, np.uint16)
        dep[::6, :] = 0
        n, p, *_ = fit_plane(dep, K, self.a, [0, 0, 1])
        self.assertAlmostEqual(n[2], 1.0)
        self.assertAlmostEqual(p[2], 1.0)


class Packets(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with zipfile.ZipFile(HERE / "65_定位_复现.zip") as z:
            rows = json.loads(z.read("demo.json"))
            cls.entries = []
            for ix in (0, 5, 6, 13):
                r = rows[ix]
                # Deliberate synthetic metadata for interface tests, no claim of live provenance.
                m = dict(
                    serial=SERIAL,
                    calibration_sha256=CAL_SHA,
                    scene="fixture",
                    target="long",
                    frame=r["id"],
                    static_before_contact=True,
                    skew_s=r.get("head_depth_skew", r["skew"]),
                    age_s=0.1,
                    time_s=float(ix),
                    sha256=r["sha"],
                )
                cls.entries.append(
                    (
                        m,
                        positions(r["state"]),
                        {
                            k: load_sample(z, r, k)
                            for k in ("left", "right", "head", "depth")
                        },
                    )
                )

    def new(self):
        m, j, x = self.entries[0]
        return BoardSession(m, j, x["head"], x["depth"])

    def sample(self, i=1):
        m, j, x = self.entries[i]
        return m.copy(), j.copy(), dict(left=x["left"], right=x["right"])

    def test_image_and_map(self):
        inst = self.new()
        first = inst.observe(*self.sample())
        self.assertEqual(first["arms"]["right"]["map_status"], "anchor_only")
        second = inst.observe(*self.sample(2))
        self.assertEqual(second["arms"]["right"]["map_status"], "relative_section")
        last = inst.observe(*self.sample(3))
        self.assertEqual(last["status"], "paired_pixels_only")
        self.assertFalse(last["motion_authorized"])
        self.assertGreater(last["arms"]["right"]["image"]["center_px"], 15)
        self.assertLess(last["arms"]["left"]["image"]["center_px"], -20)

    def test_identity_and_clock(self):
        for k, v in [
            ("scene", "unrelated"),
            ("serial", "unknown"),
            ("calibration_sha256", "bad"),
            ("age_s", 1.0),
            ("time_s", 0.0),
            ("time_s", 121.0),
            ("skew_s", 0.3),
            ("static_before_contact", False),
            ("age_s", float("nan")),
        ]:
            a = self.new()
            m, j, x = self.sample()
            m[k] = v
            self.assertEqual(a.observe(m, j, x)["status"], "observe")
            self.assertTrue(a.closed)

    def test_reused(self):
        a = self.new()
        a.observe(*self.sample())
        self.assertEqual(a.observe(*self.sample())["status"], "observe")
        self.assertFalse(a.anchors)

    def test_wrong_or_lost_arm(self):
        for both in [False, True]:
            a = self.new()
            m, j, x = self.sample()
            if both:
                x["left"], x["right"] = x["right"], x["left"]
            else:
                del x["left"]
            self.assertEqual(a.observe(m, j, x)["status"], "observe")
            self.assertTrue(a.closed)

    def test_grip_or_joint(self):
        for key, v in [
            ("right_arm_gripper", 0.45),
            ("left_arm_joint1", float("nan")),
            ("head_pitch_joint", 0.5),
        ]:
            m, j, x = self.sample()
            j[key] = v
            with self.assertRaises(ValueError):
                validate_joints(j)

    def test_blank(self):
        self.assertEqual(
            assess(np.zeros((480, 640, 3), np.uint8), self.sample()[1], "left", 0.77)[
                "status"
            ],
            "observe",
        )

    def test_surface(self):
        b = self.new().ref["depth"]
        for val in [
            dict(b, width_mm=40),
            dict(b, center=[1, 2, np.nan]),
            dict(b, end_top_m=[0.78, 0.75]),
        ]:
            with self.assertRaises(ValueError):
                validate_surface(val)

    def test_pose(self):
        a = self.new()
        m, j, x = self.sample()
        f = local_features(x["right"], j, "right", a.ref)
        b = bind(f, a.ref)
        with self.assertRaises(ValueError):
            registered(dict(f, rot=f["rot"] @ np.diag([-1, -1, 1])), a.ref, b)
        with self.assertRaises(ValueError):
            registered(dict(f, grad=dict(f["grad"], width=21)), a.ref, b)


class RepeatedScene(unittest.TestCase):
    def test_changed_class(self):
        from scene65 import pair_static

        x = dict(kind="post", center=[0.842, -0.275])
        y = dict(kind="cap", center=[0.858, -0.281])
        out = pair_static(dict(items=[x]), dict(items=[y]))
        self.assertEqual(out["records"][0]["reason"], "class_change")

    def test_missing_depth(self):
        from scene65 import pair_static

        x = dict(
            kind="post", center=[0.842, -0.275], axis=[1, 0], depth_supported=False
        )
        out = pair_static(dict(items=[x]), dict(items=[x]))
        self.assertEqual(out["records"][0]["reason"], "insufficient_depth_support")


if __name__ == "__main__":
    unittest.main()
