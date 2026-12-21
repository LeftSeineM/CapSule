"""Offline regression tests for the 65 tower guardian. No network or physical commands."""
from collections import Counter
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

from robot import DIMS, fk
import tower_start
from tower_cycle import TowerCycle, revision, startup, SERIAL
from tower_offline import COMMON, REQUIRED, task
from tower_start import replay
from tower_handoff import incident_packet
from tower_support import PlaceOnSupport, decode_depth, servo_candidate
from tower_support_replay import checker, trial_supports, ROOT, PREFIX


def bases():
    posts = {}
    for label, y in (("left_base", .15), ("right_base", -.15)):
        posts[label] = dict(center=[.68,y], axis=[1.,0.], dims=DIMS["post"],
                            support_z=.755, placed=True, stable=True, supports=["table"])
    posts["base_board"] = dict(center=[.57,0.], axis=[0.,1.], dims=DIMS["long"], support_z=.755)
    return posts


def good(phase):
    return dict.fromkeys((*COMMON, *REQUIRED[phase], "both_held", "synchronized", "left_contact",
                          "right_contact", "partial_open"), True)


class GuardTests(unittest.TestCase):
    def make_cycle(self, source="archive", observed=None):
        ctx = dict(source=source, scene_id="fake-scene", session="test", skill_version=revision())
        cycle = TowerCycle(ctx, observed or bases())
        self.addCleanup(cycle.close)
        return cycle

    def test_snapshot(self):
        status, obs, frames = replay()
        packet = startup(status, obs, frames, archive=True)
        kinds = Counter(p["kind"] for p in packet["candidates"])
        self.assertEqual((kinds["long"], kinds["short"], kinds["post"]), (1,1,4))
        self.assertEqual(packet["source"], "archive")
        with self.assertRaises(ValueError):
            startup(status, obs, frames)
        with self.assertRaisesRegex(RuntimeError, "archive"):
            self.make_cycle().dispatch(None, {}, None)

    def test_observe_output_collision_reports_startup_without_overwrite(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "existing-output"
            out.mkdir()
            sentinel = out / "keep.txt"
            sentinel.write_text("original", encoding="utf8")
            status = dict(session="fake", serial=SERIAL)
            observation = dict(session="fake", errors={})
            frames = dict.fromkeys(tower_start.VIEWS, b"fixture")
            context = dict(source="sdk", scene_id="fake-scene", candidates=[],
                           handoff="confirm_current_relations")
            with patch.object(tower_start, "existing_session",
                              return_value=(status, observation, frames)), \
                 patch.object(tower_start, "startup", return_value=context.copy()), \
                 patch("tower_handoff.emit", return_value="record") as emit, \
                 patch.object(sys, "argv", ["tower_start.py", "--observe", "--out", str(out)]):
                with self.assertRaises(FileExistsError):
                    tower_start.main()
                emit.assert_called_once()
                event = emit.call_args.args[0]
                self.assertEqual(event["binding"], dict(phase="startup"))
                self.assertEqual((event["category"], event["origin"], event["source"]),
                                 ("startup", "observation", "sdk"))
                self.assertIsInstance(event["reason"], FileExistsError)
                self.assertEqual([p.name for p in out.iterdir()], ["keep.txt"])
                self.assertEqual(sentinel.read_text(encoding="utf8"), "original")

    def test_observe_output_write_failure_reports_startup(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "new-output"
            status = dict(session="fake", serial=SERIAL)
            observation = dict(session="fake", errors={})
            frames = dict.fromkeys(tower_start.VIEWS, b"fixture")
            context = dict(source="sdk", scene_id="fake-scene", candidates=[],
                           handoff="confirm_current_relations")
            with patch.object(tower_start, "existing_session",
                              return_value=(status, observation, frames)), \
                 patch.object(tower_start, "startup", return_value=context.copy()), \
                 patch.object(Path, "write_bytes", side_effect=OSError("disk full")) as write, \
                 patch("tower_handoff.emit", return_value="record") as emit, \
                 patch.object(sys, "argv", ["tower_start.py", "--observe", "--out", str(out)]):
                with self.assertRaisesRegex(OSError, "disk full"):
                    tower_start.main()
                write.assert_called_once()
                emit.assert_called_once()
                event = emit.call_args.args[0]
                self.assertEqual((event["category"], event["origin"], event["source"]),
                                 ("startup", "observation", "sdk"))
                self.assertIsInstance(event["reason"], OSError)

    def test_replay_output_collision_does_not_emit_sdk_handoff(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "scene"
            out = Path(tmp) / "existing-output"
            out.mkdir()
            sentinel = out / "keep.txt"
            sentinel.write_text("original", encoding="utf8")
            status = dict(session="replay", serial=SERIAL)
            observation = dict(session="replay", errors={})
            frames = dict.fromkeys(tower_start.VIEWS, b"fixture")
            context = dict(source="archive", scene_id="fake-scene", candidates=[],
                           handoff="replay_only")
            with patch.object(tower_start, "replay",
                              return_value=(status, observation, frames)), \
                 patch.object(tower_start, "startup", return_value=context.copy()), \
                 patch("tower_handoff.emit", return_value="record") as emit, \
                 patch.object(sys, "argv", ["tower_start.py", "--replay", str(folder),
                                            "--out", str(out)]):
                with self.assertRaises(FileExistsError):
                    tower_start.main()
                emit.assert_not_called()
                self.assertEqual([p.name for p in out.iterdir()], ["keep.txt"])
                self.assertEqual(sentinel.read_text(encoding="utf8"), "original")

    def test_thermal_report_stops_before_planning(self):
        cycle = self.make_cycle("sdk")
        robot, planner = Mock(), Mock()
        evidence = {"right_arm_joint2_error_code": 12, "right_arm_joint2_temp": 63}
        sense = Mock(return_value=dict(stamp=1, facts=dict(fault="Motor Over Heat", diagnostics=evidence)))
        self.assertEqual(cycle.run(robot, planner, Mock(), sense), "hold")
        self.assertEqual(cycle.diagnostic["category"], "thermal")
        self.assertEqual(cycle.diagnostic["diagnostics"], evidence)
        self.assertEqual(cycle.diagnostic["target"], "deepseek/deepseek-flash")
        self.assertEqual(cycle.diagnostic["effort"], "high")
        self.assertEqual(cycle.run(robot, planner, Mock(), sense), "hold")
        self.assertEqual(sense.call_count, 1)
        self.assertEqual(len(cycle.events), 1)
        planner.assert_not_called()
        robot.execute.assert_not_called()

    def test_handoff_excludes_credentials_and_keeps_pending(self):
        cycle = self.make_cycle()
        cycle.pending = cycle.binding()
        cycle.handoff("password=sample", "unknown_sdk_result",
                      diagnostics={"token":"secret","right_arm_joint2_temp":"63"})
        packet = incident_packet(cycle.diagnostic)
        self.assertEqual(packet["diagnostics"], {"right_arm_joint2_temp":63.0})
        self.assertNotIn("sample", packet["reason"])
        self.assertTrue(packet["pending"])
        self.assertEqual(packet["incident_id"], incident_packet(cycle.diagnostic)["incident_id"])

    def test_sdk_error_emits_only_one_packet(self):
        cycle = self.make_cycle("sdk")
        with patch("tower_handoff.emit",return_value="record") as emit:
            cycle.handoff("joint limit", "local")
            cycle.handoff("same incident", "local")
        emit.assert_called_once()
        self.assertEqual(cycle.diagnostic["incident_id"],"record")
        self.assertTrue(cycle.plan.paused)

    def test_planner_handoff_preserves_original_error(self):
        for reason, category in (("IK outside transfer tolerance","planning"),
                                 ("joint margin","joint_limit")):
            cycle = self.make_cycle("sdk")
            cycle.plan.phase = "withdraw"
            robot = Mock()
            with self.assertRaisesRegex(ValueError, reason):
                cycle.run(robot, Mock(side_effect=ValueError(reason)), Mock(), Mock())
            self.assertTrue(cycle.plan.paused)
            self.assertEqual(cycle.diagnostic["category"], category)
            self.assertEqual(cycle.diagnostic["binding"]["phase"], "withdraw")
            self.assertIsNone(cycle.diagnostic["pending"])
            robot.execute.assert_not_called()

    def test_measured_progress_only(self):
        cycle = self.make_cycle()
        self.assertEqual(cycle.binding()["part"], "base_board")
        cycle.prefetch()
        goal = cycle.cache.take(("base_board","goal"))
        np.testing.assert_allclose(goal["center"], [.68,0,.793])
        old = cycle.binding()
        cycle.changed({"left_base":dict(bases()["left_base"],stable=False)})
        self.assertEqual(cycle.advance(old, 2, good("locate")), "hold")
        self.assertNotIn(("base_board","goal"), cycle.cache.pending)
        self.assertEqual(self.make_cycle(observed=cycle.observed).binding()["part"], "left_base")

    def test_live_adapter_waits_for_approved_plan(self):
        import base64
        _, observation, frames = replay()
        observation.update(session="test", errors={}, recording=dict(healthy=False))
        for name, data in frames.items():
            observation["frames"][name].update(source="sdk",stamp_s=1,
                                               base64=base64.b64encode(data).decode())
        cycle = self.make_cycle("sdk")
        robot = Mock(session="test")
        robot.observe.return_value = observation
        source = Mock(return_value=None)
        self.assertEqual(cycle.run_station(robot,source,Mock(),Mock(return_value=good("locate")),6),
                         "replan")
        self.assertEqual(cycle.plan.phase, "approach")
        robot.execute.assert_not_called()
        robot.start_recording.assert_not_called()

    def test_unconfirmed_request_cannot_be_reissued(self):
        cycle = self.make_cycle("sdk")
        cycle.plan.phase = "approach"
        cycle.pending = cycle.binding()
        robot = Mock()
        with self.assertRaisesRegex(RuntimeError, "pending"):
            cycle.dispatch(robot, {}, Mock())
        robot.execute.assert_not_called()

    def test_wrong_before_open(self):
        observed = checker(trial_supports(), 2).observed
        for name in ("left_base", "right_base"):
            observed[name].update(stable=True,supports=["table"])
        cycle = self.make_cycle(observed=observed)
        cycle.plan.phase = "seat"
        data = decode_depth((ROOT/(PREFIX+"松手_seated_depth.bin")).read_bytes())
        decision = cycle.advance(cycle.binding(), 1, dict(good("seat"),scene_version=0),
                                 depth=data, uncertainty_mm=6, capture_stamp=1)
        self.assertEqual(decision,"replan")
        self.assertEqual(cycle.plan.phase,"seat")
        self.assertFalse(cycle.events[-1]["geometry"]["support_margin_ok"])

    def test_geometric_contact_is_distinct_from_load(self):
        check = PlaceOnSupport(task()[2], bases(), 6)
        surface = dict(status="surface", center=[.68,0.,.813], axis=[0.,1.],
                       end_top_m=[.813,.813])
        self.assertEqual(check.check("seat",surface)["action"],"check_contact")
        self.assertEqual(check.check("release",dict(surface, center=[.687,0.,.813]))["action"],
                         "interrupt")
        cycle = self.make_cycle()
        cycle.plan.phase = "seat"
        cycle.board_review = Mock(return_value=dict(action="check_contact"))
        facts = dict(good("seat"), scene_version=0, right_contact=False)
        self.assertNotEqual(cycle.advance(cycle.binding(),1,facts,depth=1,uncertainty_mm=6,
                                          capture_stamp=1),"release")

    def test_continuous_stages_and_unload(self):
        cycle = self.make_cycle("sdk")
        cycle.plan.queue = type(cycle.plan.queue)([task()[2]])
        cycle.hover_review = Mock(return_value=dict(action="check_contact"))
        cycle.support = PlaceOnSupport(task()[2], bases(), 6)
        cycle.board_review = Mock(return_value=dict(action="check_contact"))
        robot = Mock()
        robot.status.return_value = dict(serial=SERIAL, session="test", busy=False, closed=False,
                                         recording=dict(healthy=True))
        robot.state_payload.return_value = dict(q=[0.]*12, grips=[.5,.5], lift_m=.5)
        robot.execute.return_value = dict(session="test",ok=True,outcome="done")
        sent = []
        def next_package(key, start, cache, correction):
            phase = key["phase"]
            sent.append(phase)
            package = dict(binding=key,start_q=start["q"],acceptance="fixture",fallback="hold")
            if phase in ("close","release"):
                target = .42 if phase == "close" else .79 if cycle.unloaded else .52
                package["command"] = dict(kind="grip",side="both",radians=target)
                if phase == "release":
                    package["release_stage"] = "open" if cycle.unloaded else "unload"
            else:
                package["command"] = dict(kind="paired" if phase in ("lift","seat","transfer")
                                          else "trajectory")
            return package
        def validate(key, start, command):
            steps = ("approach","close","lift","transfer","seat","release","withdraw")
            segment = dict(scene_version=0,ik=True,limits=True,swept=True,pair_clear=True)
            return dict(segments=dict.fromkeys(steps,segment),device_ready=True,scene_matches=True,
                        release_stage="open" if cycle.unloaded else "unload")
        def sense(key, receipt):
            stamp = key["generation"]+1
            facts = dict(good(key["phase"]), scene_version=0, measured_part=bases()["base_board"])
            return dict(stamp=stamp, facts=facts, depth=1, capture_stamp=stamp, uncertainty_mm=6)
        self.assertEqual(cycle.run(robot,next_package,validate,sense),"final_review")
        self.assertEqual(sent,["approach","align","close","lift","transfer","seat","release","release","withdraw"])
        self.assertEqual(robot.execute.call_count,9)
        self.assertFalse(cycle.plan.complete({}))

    def test_reobserve_does_not_repeat_seat(self):
        cycle = self.make_cycle("sdk")
        cycle.plan.phase = "seat"
        cycle.last_move = cycle.binding()
        cycle.last_receipt = dict(outcome="done")
        cycle.board_review = Mock(return_value=dict(action="observe"))
        facts = dict(good("seat"), scene_version=0)
        decision = cycle.advance(cycle.binding(),1,facts,depth=1,uncertainty_mm=6,capture_stamp=1)
        self.assertEqual(decision,"observe")
        robot, planner = Mock(), Mock()
        sense = Mock(return_value=dict(stamp=2, facts=facts, depth=2, uncertainty_mm=6,capture_stamp=2))
        self.assertEqual(cycle.run(robot,planner,Mock(),sense),"interrupt")
        self.assertTrue(cycle.plan.paused)
        self.assertIsNotNone(cycle.diagnostic)
        self.assertIn("interrupt", cycle.diagnostic["reason"])
        planner.assert_not_called()
        robot.execute.assert_not_called()

    def test_single_contact_blocks_lift(self):
        cycle = self.make_cycle()
        cycle.plan.phase = "close"
        self.assertEqual(cycle.advance(cycle.binding(),1,dict(good("close"),both_held=False)), "hold")
        self.assertTrue(cycle.plan.paused)

    def test_servo_keeps_grasp_offset(self):
        q = np.array([[.0546,2.30995,-1.58324,.88674,-.74025,1.72141],
                      [.11255,2.20142,-1.39188,.59720,.71164,-1.37579]])
        measured = dict(status="surface",center=[.57,.03,.794],axis=[0.,1.])
        candidate = servo_candidate(q,measured,dict(center=[.605,.03,.813],axis=[0.,1.]))
        for side in (0,1):
            shift = fk(side,candidate["end"][side])[0]-fk(side,q[side])[0]
            np.testing.assert_allclose(shift,[.012,0.,0.],atol=.0001)
        self.assertTrue(candidate["needs_path_check"])


if __name__ == "__main__":
    unittest.main()
