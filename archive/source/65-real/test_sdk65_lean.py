"""Offline tests for the lean entry. No robot, camera or x2robot connection."""
from __future__ import annotations

import base64
import json
import threading
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
from urllib.request import Request, urlopen

import numpy as np

from sdk65_lean import LeanRobot, LeanTake, ORDER, SERIAL, make_server


class Reply:
    def __init__(self, ok=True, error=""):
        self.is_success = ok
        self.error_message = error


class Param:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class FakeSDK:
    class ManipulatorControlMode:
        MANIPULATOR_JOINT_POSITIONS = 1
        MANIPULATOR_END_POSE = 0

    class RobotWorkMode:
        SDK = 3

    RobotModeParam = Param
    ManipulatorControlModeParam = Param
    JointPositions = Param
    GripperPosition = Param
    HeadPose = Param


class Stream:
    def __init__(self, cam):
        self.cam = cam
        self.closed = False

    def __iter__(self):
        return self

    def __next__(self):
        if self.closed:
            raise StopIteration
        time.sleep(0.01)
        if self.cam.device.stream_fail and self.cam.device.stream_sent >= 2:
            raise RuntimeError("camera stream fault")
        self.cam.device.stream_sent += 1
        return self.cam.message()

    def close(self):
        self.closed = True


class Camera:
    def __init__(self, device, kind):
        self.device = device
        self.kind = kind
        self.stamp_offset = -5.0 if device.stale_stamps else -0.02
        self.jpeg = b"\xff\xd8" + b"fake-jpeg" * 8 + b"\xff\xd9"
        self.depth = b"\x89PNG\r\n\x1a\n" + bytes(16) + b"\x10\x00"

    def message(self, depth=False):
        data = self.depth if depth else self.jpeg
        stamp = time.time() + self.stamp_offset
        sec = int(stamp)
        return NS(data=data, header=NS(stamp=NS(sec=sec, nanosec=int((stamp - sec) * 1e9))))

    def get_rgb_image(self, timeout=None):
        return self.message()

    def get_depth_image(self, timeout=None):
        return self.message(depth=True)

    def get_raw_image(self, timeout=None):
        return self.message()

    def get_rgb_video_stream(self):
        return Stream(self)

    def get_video_stream(self):
        return Stream(self)


class FakeArm:
    def __init__(self, device, index, arm):
        self.device = device
        self.index = index
        self.arm = arm
        self.calls = []

    def set_joint_positions(self, msg, timeout=None):
        payload = list(msg.positions)
        self.calls.append(payload)
        self.device.arm_commands.append((self.arm, payload))
        if self.device.fail_work:
            return Reply(False, "mode not active")
        with self.device.lock:
            values = np.asarray(payload, dtype=float) + self.device.error[self.index]
            self.device.q[self.index * 6:self.index * 6 + 6] = values
        return Reply()


class FakeJaw:
    def __init__(self, device, index):
        self.device = device
        self.index = index
        self.calls = []

    def set_position(self, msg, timeout=None):
        if self.device.fail_work:
            return Reply(False, "not in SDK mode")
        self.calls.append(float(msg.position))
        with self.device.lock:
            value = float(msg.position)
            if value < 0.30:
                value += 0.08
            self.device.q[12 + self.index] = value
        return Reply()


class Control:
    def __init__(self, device):
        self.device = device

    def get_manipulator_control_mode(self, timeout=None):
        if self.device.mode is None:
            raise RuntimeError("Control mode is not set")
        return NS(mode=self.device.mode)

    def set_manipulator_control_mode(self, msg, timeout=None):
        self.device.mode_calls.append(("joint", msg.mode))
        self.device.mode = msg.mode
        return Reply()

    def homing(self, timeout=None):
        self.device.calls.append("home")
        with self.device.lock:
            self.device.q[:12] = 0.0
        self.device.mode = None
        return Reply()


class FakeHead:
    def __init__(self, device):
        self.device = device
        self.calls = []

    def set_pose(self, msg, timeout=None):
        self.calls.append((float(msg.pitch), float(msg.yaw)))
        with self.device.lock:
            self.device.q[15] = float(msg.pitch)
            self.device.q[16] = float(msg.yaw)
        return Reply()


class System:
    def __init__(self, device):
        self.device = device

    def get_static_info(self, timeout=None):
        return NS(device_sn=self.device.serial)

    def set_work_mode(self, msg, timeout=None):
        self.device.work_calls.append(msg.mode)
        self.device.work_mode = msg.mode
        return Reply()


class State:
    def __init__(self, device):
        self.device = device

    def get_all_joint_states(self, timeout=None):
        with self.device.lock:
            values = list(self.device.q)
        return NS(name=list(ORDER), position=values)


class FakeDevice:
    def __init__(self, *, mode=1, stale_stamps=False, stream_fail=False):
        self.serial = SERIAL
        self.lock = threading.Lock()
        self.calls = []
        self.work_calls = []
        self.mode_calls = []
        self.arm_commands = []
        self.stream_sent = 0
        self.stale_stamps = stale_stamps
        self.stream_fail = stream_fail
        self.fail_work = False
        self.mode = mode
        self.work_mode = None
        q = np.zeros(17)
        q[:6] = [0.0021095, 0.0047932, -0.0258856, 0.0043869, -0.003624, 0.009346]
        q[6:12] = [-0.0001917, 0.0048, -0.0258856, 0.0078201, 0.013542, 0.0146866]
        q[12:] = [-0.0051498, -0.0051498, 0.5, 0.1787, -0.000183]
        self.q = q
        self.error = [np.zeros(6), np.array([0, 0, 0, 0.012, 0, 0])]
        self.head_camera = Camera(self, "head")
        self.left_arm_camera = Camera(self, "left")
        self.right_arm_camera = Camera(self, "right")
        self.left_arm = FakeArm(self, 0, "left")
        self.right_arm = FakeArm(self, 1, "right")
        self.left_gripper = FakeJaw(self, 0)
        self.right_gripper = FakeJaw(self, 1)
        self.system = System(self)
        self.robot_control = Control(self)
        self.head = FakeHead(self)
        self.state = State(self)


def owner_for(device, tmp):
    return NS(client=device, session="offline-session", base=Path(tmp) / "runs")


class LeanMotionTest(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.device = FakeDevice()
        self.robot = LeanRobot(
            owner_for(self.device, self.tmp.name),
            sdk=FakeSDK,
            root=Path(self.tmp.name) / ".sdk65",
            auto_record=False,
        )

    def test_continuous_path_and_endpoint_trim(self):
        q, grips, _ = self.robot._read_state()
        path = q.copy()
        path = [q.copy(), q.copy(), q.copy()]
        path[1][6] += 0.008
        path[2][6] += 0.008
        result = self.robot.execute(
            {
                "kind": "trajectory",
                "side": "right",
                "samples": [row.tolist() for row in path],
                "period_s": 0.02,
                "settle_s": 0.04,
                "accuracy_rad": 0.008,
            }
        )
        self.assertTrue(result["ok"], result)
        self.assertTrue(result["converged"], result)
        self.assertEqual(result["outcome"], "settled")
        self.assertGreaterEqual(result["trim_rounds"], 1)
        self.assertEqual(self.device.left_arm.calls, [])
        self.assertLess(result["residual_rad"], 0.008)
        self.assertLess(result["max_follow_error_rad"], 0.05)
        self.assertGreater(result["samples_sent"], 3)

    def test_home_exit_moves_only_requested_arm(self):
        result = self.robot.execute({"kind": "home_exit", "side": "right", "period_s": 0.02})
        self.assertTrue(result["ok"], result)
        self.assertTrue(result["converged"], result)
        self.assertEqual(self.device.left_arm.calls, [])
        self.assertGreater(len(self.device.right_arm.calls), 10)
        actual = np.asarray(result["actual_q"])
        q_before = self.device.q.copy()
        q_before[7] = 0.0
        q_before[8] = 0.0
        self.device.q[:12] = q_before[:12]
        result = self.robot.execute({"kind": "home_exit", "side": "right", "period_s": 0.02})
        self.assertTrue(result["ok"], result)
        self.assertTrue(result["converged"], result)
        actual = np.asarray(result["actual_q"])
        self.assertAlmostEqual(actual[7], 0.004, places=3)
        self.assertAlmostEqual(actual[8], -0.004, places=3)
        self.assertEqual(self.device.left_arm.calls, [])
        self.assertEqual(self.robot.control_ready, True)

    def test_following_error_aborts_stream(self):
        self.robot.execute({"kind": "grip", "side": "right", "radians": 0.79, "settle_s": 0.1})
        self.device.error[1] = np.array([0, 0.30, 0, 0, 0, 0])
        q, _, _ = self.robot._read_state()
        path = [q.copy(), q.copy()]
        path[1][6] += 0.008
        result = self.robot.execute(
            {
                "kind": "trajectory",
                "side": "right",
                "samples": [r.tolist() for r in path],
                "period_s": 0.03,
                "settle_s": 0.06,
            }
        )
        self.assertFalse(result["ok"])
        self.assertIn("following error", result["error"])

    def test_target_limits_margin_relaxed_to_real_work_area(self):
        q, _, _ = self.robot._read_state()
        path = [q.copy(), q.copy()]
        path[1][8] = -0.041
        fast = self.robot.execute(
            {
                "kind": "trajectory",
                "side": "right",
                "samples": [r.tolist() for r in path],
                "period_s": 0.02,
                "max_joint_rate_rad_s": 0.50,
            }
        )
        self.assertFalse(fast["ok"])
        self.assertIn("max_joint_rate", fast["error"])
        path[1][8] = -0.0002
        result = self.robot.execute(
            {
                "kind": "trajectory",
                "side": "right",
                "samples": [r.tolist() for r in path],
                "period_s": 0.06,
                "max_joint_rate_rad_s": 0.50,
            }
        )
        self.assertFalse(result["ok"])
        self.assertIn("too close", result["error"])
        self.assertEqual(self.device.right_arm.calls, [])

    def test_grip_does_not_require_commanded_angle(self):
        result = self.robot.execute({"kind": "grip", "side": "right", "radians": 0.24, "settle_s": 0.1})
        self.assertTrue(result["ok"], result)
        self.assertAlmostEqual(result["actual_grips"][1], 0.32, places=3)
        self.assertEqual(self.device.right_gripper.calls, [0.24])

    def test_legacy_segment_and_grip_commands_run_without_translation(self):
        q, _, _ = self.robot._read_state()
        waypoints = q.reshape(2, 6).tolist()
        goal = np.asarray(waypoints)
        goal[1, 0] += 0.012
        result = self.robot.execute(
            {"op": "segment", "side": 1, "path": [waypoints, goal.tolist()], "speed": 0.70, "period_s": 0.02}
        )
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["kind"], "segment")
        self.assertEqual(result["outcome"], "settled")
        self.assertEqual(self.device.left_arm.calls, [])
        opened = self.robot.execute({"op": "grip", "side": 1, "target": 0.79, "settle_s": 0.1})
        self.assertTrue(opened["ok"], opened)
        self.assertAlmostEqual(opened["actual_grips"][1], 0.79, places=2)

    def test_free_space_rate_ceiling_raised_and_still_checked(self):
        q, _, _ = self.robot._read_state()
        path = [q.copy(), q.copy()]
        path[1][6] += 0.025
        accepted = self.robot.execute(
            {
                "kind": "trajectory",
                "side": "right",
                "samples": [row.tolist() for row in path],
                "period_s": 0.035,
                "settle_s": 0.04,
            }
        )
        self.assertTrue(accepted["ok"], accepted)
        self.assertTrue(accepted["converged"], accepted)
        q, _, _ = self.robot._read_state()
        path = [q.copy(), q.copy()]
        path[1][6] += 0.040
        rejected = self.robot.execute(
            {
                "kind": "trajectory",
                "side": "right",
                "samples": [row.tolist() for row in path],
                "period_s": 0.035,
                "settle_s": 0.04,
            }
        )
        self.assertFalse(rejected["ok"])
        self.assertIn("max_joint_rate", rejected["error"])

    def test_legacy_paired_command_uses_feedback_loop(self):
        chain = {
            "base": np.eye(4).tolist(),
            "axes": [[0.0, 0.0, 1.0]] * 6,
            "fixed": [np.eye(4).tolist()] * 6,
            "tcp": [0.10, 0.0, 0.0],
        }
        first = [0.02, 0.02, -0.02, 0.02, 0.02, 0.02]
        goal = list(first)
        goal[0] += 0.02
        self.device.error = [np.zeros(6), np.zeros(6)]
        self.device.q[:12] = np.asarray([first, first], dtype=float).reshape(12)
        self.device.q[12:14] = 0.40
        result = self.robot.execute(
            {
                "op": "paired",
                "path": [[[row for row in first], [row for row in first]], [[row for row in goal], [row for row in goal]]],
                "chains": [chain, chain],
                "speed_mps": 0.04,
                "grip": [0.34, 0.46],
            }
        )
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["outcome"], "done")
        self.assertGreater(len(self.device.left_arm.calls), 5)
        self.assertGreater(len(self.device.right_arm.calls), 5)

    def test_mode_auto_enable_uses_sdk_readback(self):
        self.device.mode = None
        result = self.robot.execute({"kind": "grip", "side": "right", "radians": 0.79, "settle_s": 0.1})
        self.assertTrue(result["ok"], result)
        self.assertEqual(self.device.work_calls, [FakeSDK.RobotWorkMode.SDK])
        self.assertEqual(self.device.mode_calls, [("joint", 1)])
        self.assertTrue(self.robot.control_ready)

    def test_stale_joint_mode_does_not_skip_work_enable(self):
        self.assertEqual(self.device.mode, 1)
        self.assertIsNone(self.device.work_mode)
        self.robot._ensure_control()
        self.robot._ensure_control()
        self.assertEqual(self.device.work_calls, [FakeSDK.RobotWorkMode.SDK])
        self.assertEqual(self.device.mode_calls, [("joint", 1)])

    def test_grip_timeout_does_not_report_success(self):
        from unittest.mock import patch
        command = dict(kind="grip", side="right", radians=.79, settle_s=.1)
        with patch("sdk65_lean.time.monotonic", side_effect=[0., 10.]):
            with self.assertRaisesRegex(RuntimeError, "settle"):
                self.robot._execute_grip(command)

    def test_home_uses_vendor_homing_then_reactivates_joint_mode(self):
        self.device.q[12:14] = [0.72, 0.72]
        self.device.q[15] = 0.0
        result = self.robot.execute({"kind": "home"})
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["outcome"], "home")
        self.assertEqual(self.device.calls, ["home"])
        self.assertTrue(self.robot.control_ready)
        self.assertAlmostEqual(result["state"]["head_pitch_rad"], 0.179474, places=5)
        self.assertAlmostEqual(self.device.head.calls[-1][0], 0.179474, places=5)
        self.assertEqual(self.device.left_gripper.calls[-1], 0.0)
        self.assertEqual(self.device.right_gripper.calls[-1], 0.0)
        again = self.robot.execute({"kind": "grip", "side": "right", "radians": 0.79, "settle_s": 0.1})
        self.assertTrue(again["ok"], again)
        self.assertTrue(self.robot.control_ready)


class LeanObservationTest(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.device = FakeDevice(stale_stamps=True)
        self.root = Path(self.tmp.name) / ".sdk65"

    def robot(self, auto=False):
        return LeanRobot(
            owner_for(self.device, self.tmp.name),
            sdk=FakeSDK,
            root=self.root,
            auto_record=auto,
            take_name="offline-take",
        )

    def test_recording_logs_old_timestamps_instead_of_failing(self):
        robot = self.robot(auto=True)
        time.sleep(0.08)
        self.assertTrue(robot.take.healthy(), robot.take.summary())
        self.assertTrue(all(v["clock_outliers"] > 0 for v in robot.take.stats.values()))
        report = robot.close()["recording"]
        self.assertTrue(report["complete"], report)
        self.assertEqual(sum(v["frames"] for v in report["cameras"].values()) > 0, True)

    def test_deferred_take_only_starts_once(self):
        robot = self.robot()
        self.addCleanup(robot.close)
        robot.observe(["head"])
        self.assertIsNone(robot.take)
        self.assertTrue(robot.start_recording()["healthy"])
        original = robot.take
        robot.start_recording()
        self.assertIs(robot.take, original)
        self.assertTrue(robot.close()["recording"]["complete"])

    def test_observe_has_no_timestamp_sync_gate(self):
        robot = self.robot(auto=False)
        result = robot.observe(["head", "depth", "left", "right"], include_images=True)
        self.assertTrue(result["ok"])
        self.assertEqual(result["errors"], {})
        self.assertEqual(set(result["frames"]), {"head", "depth", "left", "right"})
        for meta in result["frames"].values():
            self.assertIn("base64", meta)
            self.assertGreater(len(base64.b64decode(meta["base64"])), 10)
        self.assertEqual(self.device.arm_commands, [])

    def test_http_observe_execute_stop_finish(self):
        robot = self.robot(auto=False)
        server = make_server(robot, "127.0.0.1", 0)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        base = f"http://127.0.0.1:{server.server_address[1]}"

        def call(path, body=None):
            data = None if body is None else json.dumps(body).encode()
            req = Request(base + path, data=data, headers={"Content-Type": "application/json"})
            with urlopen(req, timeout=10) as response:
                return json.loads(response.read())

        try:
            self.assertTrue(call("/status")["ok"])
            observed = call("/observe", {"views": ["head", "right"], "include_images": True})
            self.assertTrue(observed["ok"])
            self.assertIn("head", observed["frames"])
            self.assertIn("base64", observed["frames"]["head"])
            acted = call("/execute", {"kind": "grip", "side": "right", "radians": 0.79, "settle_s": 0.1})
            self.assertTrue(acted["ok"], acted)
            stopped = call("/stop", {})
            self.assertTrue(stopped["stop_requested"])
            finished = call("/finish", {})
            self.assertTrue(finished["ok"])
        finally:
            server.shutdown()
            server.server_close()
            thread.join(2)
            robot.close()


if __name__ == "__main__":
    unittest.main()
