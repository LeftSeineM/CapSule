"""Check coupled sensor adapters on recorded data, with no live transport."""

import sys, tarfile, io, json, unittest
from pathlib import Path

T = Path(__file__).resolve().parent
sys.path.insert(0, str(T.parents[1] / ".tmp/cap_cv"))
from tower_common import *
from dataclasses import replace

S = T.parents[1] / ".tmp/height65_dec19/v005_live"


def load(p):
    return json.loads(p.read_bytes())


def sim():
    with tarfile.open(T / "270737.tar") as z:
        with np.load(
            io.BytesIO(z.extractfile("270737/obs_survey.npz").read()),
            allow_pickle=False,
        ) as p:
            return {k: p[k] for k in p.files}


def real(i):
    d = S / "fixed"
    r = load(d / "records.json")["records"][i]
    f = {k: (d / v["file"]).read_bytes() for k, v in r["frames"].items()}
    return load(S.parent / "v005_owner.json"), r, f


class Common(unittest.TestCase):
    def test_queue(self):
        a, b = review(isaac(sim())), review(sdk65(*real(1)))
        self.assertEqual(a["queue"], b["queue"])
        self.assertEqual(len(a["queue"]), 8)
        self.assertEqual(a["next_part"], b["next_part"])
        self.assertEqual(a["next_part"], "left_base")
        self.assertFalse(a["motion"] or b["motion"])

    def test_real_reject(self):
        o, x, f = real(1)
        for v in [dict(o, serial="85"), dict(o, busy=True), dict(o, session="stale")]:
            with self.assertRaises(ValueError):
                sdk65(v, x, f)
        with self.assertRaises(ValueError):
            sdk65(o, x, dict(f, left=b"bad"))
        self.assertEqual(review(sdk65(*real(2)))["phase"], "observe")

    def test_observations(self):
        p = sim()
        from evidence import Hold

        with self.assertRaises(Hold):
            isaac(p, p)
        s = isaac(p)
        self.assertEqual(review(replace(s, items=s.items[:-1]))["phase"], "observe")

    def test_supports(self):
        ref = isaac(sim())
        a = dict(
            placed=True,
            stable=True,
            supports=["table"],
            dims=[0.062, 0.038, 0.038],
            center=[0.68, 0.14],
            support_z=0.753,
            axis=[1.0, 0.0],
        )
        x = dict(left_base=a, right_base=dict(a, center=[0.68, -0.14]))
        ans = review(ref, x)
        self.assertEqual(ans["next_part"], "base_board")
        np.testing.assert_allclose(ans["bridge"]["center"], [0.68, 0, 0.791])
        self.assertEqual(
            review(ref, dict(x, right_base=dict(a, stable=False)))["next_part"],
            "right_base",
        )
        with self.assertRaises(ValueError):
            review(ref, dict(x, right_base=dict(a, support_z=0.77)))

    def test_same_phase_contract(self):
        from tower_offline import COMMON, REQUIRED, PHASES

        for obs in [isaac(sim()), sdk65(*real(1))]:
            session = ReviewSession(obs)
            facts = dict.fromkeys(COMMON + REQUIRED["locate"], True)
            self.assertEqual(
                session.observe(obs, "left_base", "locate", 0, facts), PHASES[1]
            )
            self.assertEqual(
                session.observe(obs, "left_base", "locate", 0, facts), "stale"
            )
            self.assertFalse(session.complete({}))
            with self.assertRaises(ValueError):
                session.observe(
                    replace(obs, identity="other"), "left_base", "locate", 0, facts
                )
            self.assertEqual(
                ReviewSession(obs).observe(obs, "left_base", "locate", 0, {}), "hold"
            )


if __name__ == "__main__":
    unittest.main()
