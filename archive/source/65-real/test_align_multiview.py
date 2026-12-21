"""Regression checks with archived observations only."""
import json
import unittest
from unittest.mock import patch
import numpy as np

from align import AlignWorker
from align_multiview import recover, check_stations
from align_multiview_replay import BASELINE, CASES, evaluate, load_case, check_entry
from robot import DIMS
from tower_support import decode_depth


class FusionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.old = json.loads(BASELINE.read_bytes())["grasp"]
        cls.cases = {row[0]:row for row in map(load_case, CASES)}

    def setUp(self):
        self.worker = AlignWorker()
        self.addCleanup(self.worker.close)

    def test_unresolved_and_recovered(self):
        decisions = {}
        for name,case in self.cases.items():
            if self.old[name]["review"]["action"]!="observe":
                continue
            record,_ = evaluate(case,self.worker,True)
            check_entry(case,record)
            self.assertNotEqual(record["action"],"aligned")
            if record["action"]=="align":
                self.assertTrue(record["candidate"]["needs_path_check"])
                self.assertTrue(np.isfinite(record["candidate"]["end"]).all())
            decisions[name.split("_")[-1]] = record["fusion"].get("reason","candidate")
        self.assertEqual(decisions,dict(touchone="no_depth",touchtwo="candidate",
            frontlefttouch="weak_edge_pair",retryboard="candidate",inboardtouch="candidate",
            wristtouch="end_conflict",prepfinetouch="ends_uncertain"))

    def test_fast_path(self):
        with patch("align_multiview_replay.recover") as fuse:
            for name,case in self.cases.items():
                original = self.old[name]["review"]["action"]
                if original!="observe":
                    self.assertEqual(evaluate(case,self.worker,True)[0]["action"],original)
            fuse.assert_not_called()

    def test_missing_view_and_no_depth(self):
        name,kind,sides,top,joints,raw,_ = self.cases["65_全程续跑_retryboard"]
        measured = self.old[name]["measured"]
        depth = decode_depth(raw["depth"])
        for k in ["head","left","right"]:
            missing = {v:b for v,b in raw.items() if v!=k}
            self.assertNotIn("review",recover(measured,missing,depth,joints,sides,top,kind))
        self.assertNotIn("review",recover(measured,raw,np.zeros_like(depth),joints,sides,top,kind))

    def test_wrong_station(self):
        name = "65_长板内移_inboardtouch"
        record,_ = evaluate(self.cases[name],self.worker,True)
        fusion = record["fusion"]
        measured = fusion["measurements"]
        swapped = dict(left=measured["right"],right=measured["left"])
        result = check_stations(swapped,fusion["head"]["surface"],DIMS["long"])
        self.assertEqual(result["reason"],"outside_grasp_area")

    def test_same_measurements_in_serial(self):
        for name,case in self.cases.items():
            if self.old[name]["review"]["action"]!="observe":
                continue
            _,kind,sides,top,joints,raw,_ = case
            measured = self.old[name]["measured"]
            args = (measured,raw,decode_depth(raw["depth"]),joints,sides,top,kind)
            self.assertEqual(recover(*args),recover(*args,self.worker))


if __name__=="__main__":
    unittest.main()
