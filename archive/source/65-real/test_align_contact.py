"""Offline regression fixtures. Labels refer to visual judgement, not measured force."""
import unittest
import cv2
import numpy as np

from align_contact import capture_screen, contact_veto
from align_contact_replay import original, previous, score
from align_vision import image_measure
from robot import DIMS
from tower_cycle import TowerCycle
from tower_offline import task


class ContactTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows,_ = score(original(),"development")
        cls.extra,_ = score(previous(),"control")

    def test_marked_wrists(self):
        marks = {r["name"].split("_")[-1]+":"+r["side"]:r["report"]["status"]
                 for r in self.rows}
        for label in ("touchone:left","frontlefttouch:left","wristtouch:left","prepfinetouch:left"):
            self.assertEqual(marks[label],"no_veto")
        for label in ("wristtouch:right","prepfinetouch:right"):
            self.assertEqual(marks[label],"adjust")

    def test_stability_and_controls(self):
        for r in self.rows+self.extra:
            self.assertEqual(set(r["perturbations"].values()),{r["report"]["status"]})
        self.assertEqual(len(self.extra),12)
        self.assertTrue(all(r["report"]["status"]=="no_veto" for r in self.extra))
        self.assertTrue(all(r["report"]["status"]=="no_veto" for r in self.rows
                            if "inboardtouch" in r["name"]))

    def test_no_missing_or_blank_pass(self):
        image = np.zeros((480,640,3),np.uint8)
        for cue in (None,self.rows[-1]["cue"]):
            report = capture_screen(image,{}, "left",DIMS["long"],cue)
            self.assertEqual(report["status"],"unknown")

    def test_only_affected_side_and_no_automatic_command(self):
        name,kind,z,pose,paths = next(r for r in original() if r[0].endswith("wristtouch"))
        measurements = {s:image_measure(p.read_bytes(),pose,s,z,kind) for s,p in paths.items()}
        self.assertEqual(contact_veto(measurements)["adjust"],["right"])
        context = dict(source="archive",scene_id=name,session="test",skill_version="test")
        cycle = TowerCycle(context,{})
        self.addCleanup(cycle.close)
        cycle.plan.queue.clear()
        cycle.plan.queue.append(task()[2])
        cycle.plan.phase="align"
        cycle.plan.accepted.update(["left_base","right_base"])
        from tower_offline import COMMON
        facts=dict.fromkeys(COMMON,True)
        facts.update(local_align=True,parallel=True,centered=True,wrist_measurements=measurements)
        self.assertEqual(cycle.advance(cycle.binding(),1,facts),"replan")
        self.assertEqual(cycle.plan.phase,"align")
        self.assertTrue(cycle.plan.paused)
        self.assertIsNone(cycle.correction)


if __name__=="__main__":
    unittest.main()
