"""Pure geometry and archived SDK data only. No transport."""
import base64
import hashlib
import unittest
from unittest.mock import Mock
from threading import Event
import numpy as np

from align import Align, AlignWorker
from align_vision import image_measure, grasp_review, seat_offset
from robot import DIMS, fk, solve
from tower_offline import task
from tower_cycle import TowerCycle, revision
from test_tower_cycle import bases, good
from align_replay import original_cases, tower_top, ROOT


class AlignTest(unittest.TestCase):
    def test_symmetry_and_active_axes(self):
        source = dict(center=[0,0,.9],axis=[0.,1.])
        goal = dict(center=[.003,0,.8],axis=[0.,-1.])
        self.assertEqual(Align(4,3).evaluate(source,goal)["action"],"aligned")
        self.assertEqual(Align(4,3,axes=("z",)).evaluate(source,goal)["action"],"replan")
        for bad in (None,{},dict(center=[0,np.nan],axis=[0,1]),dict(center=[0,1],axis=[0,0])):
            self.assertEqual(Align(4,3).evaluate(bad,goal)["action"],"observe")

    def test_async_stale(self):
        worker = AlignWorker()
        gate = Event()
        self.addCleanup(worker.close)
        self.addCleanup(gate.set)
        a = worker.submit({"generation":0},1,{"left":(gate.wait,(1,))})
        b = worker.submit({"generation":1},2,{"left":(int,("4",))})
        self.assertIsNone(worker.collect(a,{"generation":0}))
        self.assertEqual(worker.collect(b,{"generation":1}),{"left":4})
        self.assertIsNone(worker.collect(b,{"generation":1}))

    def test_held_offset_single(self):
        q = np.array([[.0546,2.30995,-1.58324,.88674,-.74025,1.72141],
                      [.11255,2.20142,-1.39188,.59720,.71164,-1.37579]])
        start = fk(1,q[1])[0]
        obj = dict(center=(start + [.02,0.,0.]).tolist(),axis=[1.,0.])
        goal = dict(center=obj["center"],axis=[np.cos(.1),np.sin(.1)])
        step = Align(3,2).candidate(q,obj,goal,(1,),fk,solve)
        np.testing.assert_allclose(step["end"][0],q[0])
        np.testing.assert_allclose(fk(1,step["end"][1])[0]-start,
                                   [.02*(1-np.cos(np.pi/60)),-.02*np.sin(np.pi/60),0],atol=1e-5)

    def test_wrist_to_correction_then_reobserve(self):
        case = next(c for c in original_cases() if c[0].endswith("mainrightuptouch"))
        _,args = case[2]["right"]
        m = image_measure(*args)
        q = [args[1][f"{s}_arm_joint{i}"] for s in ("left","right") for i in range(1,7)]
        cycle = TowerCycle(dict(source="archive",session="archive",scene_id="one",skill_version="fixture"),{})
        self.addCleanup(cycle.close)
        cycle.plan.queue.clear()
        cycle.plan.queue.append(task()[3])
        cycle.plan.accepted.add("base_board")
        cycle.plan.phase = "approach"
        facts = dict(good("approach"),q=q,wrist_measurements={"right":m},side="right",
                     unloaded_clear=True,local_align=True)
        self.assertEqual(cycle.advance(cycle.binding(),1,facts),"align")
        self.assertTrue(cycle.correction["proposal"]["needs_path_check"])
        cycle.phase_package = {"binding":cycle.binding()}
        package = cycle.correction_package(cycle.binding())
        self.assertEqual(package["command"]["side"],"right")
        self.assertEqual(cycle.advance(cycle.binding(),2,facts),"interrupt")
        self.assertTrue(cycle.plan.paused)

    def test_partial_cannot_certify_both_axes(self):
        pose = dict(center=[0,0,0],axis=[0,1])
        m = dict(action="measured",source=pose,target=pose,transverse_only=True)
        self.assertEqual(grasp_review({"left":m},DIMS["long"])["action"],"observe")

    def test_station_reads_archived_wrist_and_never_writes_without_review(self):
        case = next(c for c in original_cases() if c[0].endswith("mainrightuptouch"))
        raw, joints, _, top, kind = case[2]["right"][1]
        state = dict(q=[joints[f"{s}_arm_joint{i}"] for s in ("left","right") for i in range(1,7)],
                     positions=joints,grips=[.77,.77],lift_m=.5)
        packet = {}
        for name in ("head","depth","left","right"):
            path = ROOT/(case[0]+"_"+name+(".bin" if name=="depth" else ".jpg"))
            data = path.read_bytes()
            packet[name] = dict(sha256=hashlib.sha256(data).hexdigest(),source="sdk",
                                stamp_s=1,base64=base64.b64encode(data).decode())
        robot = Mock(session="offline-fixture")
        robot.observe.return_value = dict(session=robot.session,errors={},frames=packet,state=state,
                                          recording={"healthy":True})
        robot.status.return_value = dict(session=robot.session,serial="CONFIGURE_DEVICE_SERIAL",
                                         busy=False,closed=False,recording={"healthy":True})
        robot.state_payload.return_value = state
        ctx = dict(source="sdk",session=robot.session,skill_version=revision(),scene_id="test")
        cycle = TowerCycle(ctx,dict(right_middle=dict(support_z=top-DIMS[kind][2],dims=DIMS[kind],
                                                     axis=[1,0],center=[.7,-.3])))
        self.addCleanup(cycle.close)
        cycle.plan.queue.clear()
        cycle.plan.queue.append(task()[3])
        cycle.plan.phase = "approach"
        cycle.last_move = cycle.binding()
        cycle.last_receipt = dict(ok=True)
        cycle.phase_package = dict(binding=cycle.binding(),command={"side":"right"})
        measure = Mock(return_value=dict(good("approach"),unloaded_clear=True))
        validate = Mock(return_value=dict(segments={},scene_matches=True,device_ready=True))
        planner = Mock()
        with self.assertRaisesRegex(ValueError,"refresh motion review"):
            cycle.run_station(robot,planner,validate,measure,6)
        self.assertEqual(validate.call_args.args[2]["side"],"right")
        planner.assert_not_called()
        robot.execute.assert_not_called()

    def test_top_and_contact(self):
        data = tower_top()
        self.assertGreater(abs(data["umstableview"]["review"]["yaw_deg"]),70)
        self.assertEqual(data["tmcapseat"]["review"]["action"],"align")
        scene = dict(upper_board=dict(center=[.65,0],axis=[0.,1.],support_z=.84,
                                      dims=DIMS["short"],placed=True),cap={})
        cycle = TowerCycle(dict(source="archive",session="test",scene_id="one",skill_version="fixture"),scene)
        self.addCleanup(cycle.close)
        cycle.plan.queue.clear()
        cycle.plan.queue.append(task()[6])
        cycle.plan.accepted.add("upper_board")
        cycle.plan.phase = "seat"
        pose = dict(center=[.67,0,.874],axis=[0.,1.])
        facts = dict(good("seat"),local_align=True,scene_version=0,measured_pose=pose)
        self.assertEqual(cycle.advance(cycle.binding(),1,facts),"replan")
        self.assertIsNone(cycle.correction)
        self.assertTrue(cycle.plan.paused)

    def test_ambiguous_post_evidence(self):
        report = dict(yaw=0.,wrist=21.,direct=-20.,grip_shift=0.,end=100.,board_size=[376.,66.])
        self.assertEqual(seat_offset(report)["action"],"observe")

    def test_missing_one_wrist(self):
        cycle = TowerCycle(dict(source="archive",session="test",scene_id="one",skill_version="fixture"),bases())
        self.addCleanup(cycle.close)
        cycle.plan.phase = "align"
        facts = dict(good("align"),local_align=True,wrist_measurements={"left":{}})
        self.assertEqual(cycle.advance(cycle.binding(),1,facts),"observe")
        self.assertEqual(cycle.plan.phase,"align")


if __name__=="__main__":
    unittest.main()
