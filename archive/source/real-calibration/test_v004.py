import unittest
from v004_local import *
from v004_height import samples, SERIAL
from v004_eval import frozen


class TestV004(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        _, _, cls.st, _, _, cls.depth = next(samples())

    def test_table(self):
        r = table_at(SERIAL, self.st, self.depth, [600, 0])
        self.assertAlmostEqual(r["table_reference_mm"], 752.252, 2)
        self.assertFalse(r["motion"])
        self.assertIsNone(r["absolute_accuracy_mm"])

    def test_invalid(self):
        for serial, st, d, xy in [
            ("85", self.st, self.depth, [600, 0]),
            (SERIAL, dict(self.st, lift_m=float("nan")), self.depth, [600, 0]),
            (SERIAL, dict(self.st, head_pitch_rad=0), self.depth, [600, 0]),
            (SERIAL, self.st, self.depth, [950, 0]),
            (SERIAL, self.st, np.zeros_like(self.depth), [600, 0]),
            (SERIAL, self.st, self.depth.astype(float), [600, 0]),
        ]:
            with self.subTest(serial=serial, xy=xy), self.assertRaises(ValueError):
                table_at(serial, st, d, xy)

    def test_contact(self):
        self.assertEqual(blocked_contact()["status"], "blocked")
        a = dict(
            observed_pad_z_mm=700,
            reference_z_mm=701,
            metrology_bound_mm=1,
            compression_bound_mm=1,
            time_bound_s=0.1,
            normal_speed_bound_mm_s=10,
        )
        r = compare_first_contact(**a)
        self.assertEqual(r["interval_mm"], [-4, 2])
        self.assertFalse(r["motion"] or r["global_update"])
        for val in [0, -1, None, np.nan]:
            with self.assertRaises(ValueError):
                compare_first_contact(**dict(a, time_bound_s=val))

    def test_split(self):
        t = load(ROOT / "v004_lens.json")
        for k in frozen():
            self.assertTrue(
                set(t[k]["train"]).isdisjoint(x["pose"] for x in t[k]["test"])
            )
        d = load(ROOT / "v004_height.json")
        self.assertEqual(len(set(a["sha"] for a in d["frames"])), 24)
        for a in d["frames"]:
            self.assertTrue(np.all(np.array(a["test_tiles"]).sum(1) % 2 == 1))


if __name__ == "__main__":
    unittest.main()
