import unittest
from table65 import *
from table65_client import from_owner
from v014_validate import (
    raw_burst,
    ortho,
    compare,
    ROOT,
    S,
    detect,
    rgb,
    object_stats,
    save,
    load,
    burst,
    digest,
    FIX,
)
from v012_planes import pose


class Check(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = read(ROOT / "v014_markerless.npz")
        cls.rows, _ = raw_burst(S / load(ROOT / "v014_noboard.json")["source"])
        cls.batch = [r[:3] for r in cls.rows]

    def test_no_grid(self):
        self.assertTrue(all(detect(rgb(f["head"])) is None for _, _, _, f in self.rows))
        m = build(SN, self.batch)
        np.testing.assert_equal(m["status"], self.m["status"])

    def test_coordinates(self):
        for _, _, j, _ in self.rows:
            O, R = optics(j)
            M = pose(j)
            np.testing.assert_allclose(M[:3, 3] * 1000, O, atol=1e-6)
            np.testing.assert_allclose(R, M[:3, :3], atol=1e-7)

    def test_pixel(self):
        j = dict(
            zip(
                ["lift_joint", "head_pitch_joint", "head_yaw_joint"],
                np.median(self.m["pose"], 0)[:3],
            )
        )
        for u, v, h in [(642, 530, 0), (635, 330, 20), (500, 511, 0)]:
            xyz = pixel_xy(self.m, u, v, h)["xyz_mm"]
            np.testing.assert_allclose(
                xyz, ortho([[u, v]], self.m["plane"] + [0.0, 0.0, h], j)[0], atol=0.001
            )

    def test_reject(self):
        for key in [
            (0.0, 0.0, 0.0),
            (540, np.nan, 1.0),
            (600, 0, -2),
            (950, 0, 1),
            (351, 20, 5),
        ]:
            with self.assertRaises(ValueError):
                query(self.m, *key)
        for serial, frames in [
            ("85", self.batch),
            (SN, self.batch[:2]),
            (SN, self.batch[::-1]),
        ]:
            with self.assertRaises(ValueError):
                build(serial, frames)

    def test_partial(self):
        self.assertIsNone(query(self.m, 865, 0)["surface_z_mm"])
        self.assertFalse(query(self.m, 840, 0, 45)["patch_complete"])
        self.assertFalse(query(self.m, 840, 0)["authorized_motion"])
        self.assertEqual(query(self.m, 840, 0)["status"], "raised")
        self.assertTrue(query(self.m, 540, 0, 20)["patch_table_only"])

    def test_motion(self):
        batch = self.batch.copy()
        t, d, j = batch[-1]
        batch[-1] = t, d, dict(j, head_pitch_joint=0.34)
        with self.assertRaises(ValueError):
            build(SN, batch)
        with self.assertRaises(ValueError):
            build(SN, [(t, np.zeros_like(d), j) for t, d, j in self.batch])

    def test_owner(self):
        a = load(S / "v013_owner.json")
        seq = burst(S / "v013_live/restore")
        now = seq[-1][0]["frames"]["depth"]["stamp_s"] + 0.05
        m, _ = from_owner(a, seq, device_now_s=now)
        with self.assertRaises(ValueError):
            from_owner(a, seq, device_now_s=now + 30)
        np.testing.assert_allclose(m["plane"], read(ROOT / "v014_table.npz")["plane"])
        with self.assertRaises(ValueError):
            from_owner(dict(a, busy=True), seq, device_now_s=now)

    def test_freeze(self):
        self.assertEqual(digest(ROOT / "v014_frozen.json"), FIX)
        ref = load(ROOT / "v014_frozen.json")
        self.assertEqual(ref["train"], ["A", "B"])
        self.assertEqual(digest(ROOT / "v014_table.npz"), ref["baseline_plane_hash"])

    def test_repeat(self):
        d = S / "desk65_530e9f71a954"
        r, qual = raw_burst(d)
        m2 = read(d / "map.npz")
        self.assertTrue(all(detect(rgb(f["head"])) is None for _, _, _, f in r))
        q = compare(self.m, m2)
        o = object_stats(r, m2)
        self.assertGreater(q["same_support_cells"], 5000)
        save(
            ROOT / "v014_repeat.json",
            dict(
                independent_burst_same_boot=True,
                source=d.name,
                quality=qual,
                comparison=q,
                plank=o,
                plane=m2["plane"],
            ),
        )


if __name__ == "__main__":
    unittest.main()
