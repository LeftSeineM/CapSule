import unittest
from v012_planes import *


class PlaneTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.r = load(ROOT / "v012_planes.json")

    def test_factory_pose(self):
        T0 = pose(
            dict(
                head_pitch_joint=0.179474,
                head_yaw_joint=-0.00018310546875,
                lift_joint=0.5000004577636718,
            )
        )
        self.assertLess(np.linalg.norm(T0[:3, 3] - CAL["depth"][0]), 0.00001)
        self.assertLess(
            np.linalg.norm(
                T0[:3, :3] - Rotation.from_quat(CAL["depth"][1]).as_matrix()
            ),
            0.0001,
        )

    def test_identification(self):
        self.assertEqual(len(self.r["points"]), 14)
        self.assertEqual(len(self.r["depth_frames"]), 21)
        self.assertFalse(self.r["deploy"])
        for a in self.r["prior_annotation"]:
            self.assertTrue(a["all_contact_by_user"])
            self.assertEqual(digest(ROOT / a["file"]), a["sha256"])

    def test_loo(self):
        r = self.r
        sample = np.array([v["lowest"] for v in r["points"]])
        J = np.array(r["exploratory_jacobian_mm_per_rad"])
        features = np.c_[np.ones(14) * 8, np.tile([1, -1], 7) * 5, 0.01 * J[:, 1:3]]
        for i in range(7):
            test = np.arange(2 * i, 2 * i + 2)
            tr = np.delete(np.arange(14), test)
            coeff = np.median(np.delete(np.array(r["depth_by_pair"]), i, axis=0), 0)
            d = sample[:, 2] - design(sample) @ coeff
            w = np.linalg.lstsq(
                np.vstack([features[tr], np.eye(4)]),
                np.r_[d[tr], np.zeros(4)],
                rcond=None,
            )[0]
            expected = np.array([r["points"][k]["heldout"]["J23"] for k in test])
            np.testing.assert_allclose(
                d[test] - features[test] @ w, expected, atol=1e-6
            )

    def test_known_plane(self):
        rng = np.random.default_rng(32)
        xy = rng.uniform([380, -440], [870, 450], size=(48000, 2))
        truth = np.array([0.28, -0.56, 753.5])
        z = design(xy) @ truth + rng.normal(0, 1.2, len(xy))
        z[(xy[:, 0] > 540) & (xy[:, 0] < 620)] += 20
        p, _, _, _ = fit_table(np.c_[xy, z], np.array([[750, 0]]))
        np.testing.assert_allclose(p, truth, atol=0.12)

    def test_evidence(self):
        self.assertTrue(all(a["skew_ms"] <= 150 for a in self.r["depth_frames"]))
        self.assertTrue(all(a["span_rad"] < 0.005 for a in self.r["points"]))
        self.assertTrue(all(a["n_used"] >= 35 for a in self.r["depth_frames"]))


if __name__ == "__main__":
    unittest.main()
