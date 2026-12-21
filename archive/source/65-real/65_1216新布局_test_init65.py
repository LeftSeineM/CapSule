"""Offline contract and safety tests for init65; no SDK or device is used."""
from __future__ import annotations

from collections import deque
from datetime import datetime, timezone
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import init65


SCENE_OBSERVATION = (
    Path(__file__).resolve().parents[1]
    / "scene-dcec3596fcd340aa97aab6b9b4814aae"
    / "second"
    / "observation.json"
)
DEFAULT_LIFT_SEQUENCE = (0.740, 0.660, 0.580, 0.520, 0.504, 0.5005, 0.5002)
ALLOWED_CONTROLLERS = (
    "left_gripper_controller",
    "right_gripper_controller",
    "left_arm_joint_controller",
    "right_arm_joint_controller",
    "lift_absolute_movej_controller",
    "safety_controller",
)
WRITE_CALLS = {
    "system.set_work_mode",
    "robot_control.homing",
    "robot_control.set_manipulator_control_mode",
    "head.set_pose",
    "lift.set_lift_position",
}
READ_CALLS = {
    "system.get_static_info",
    "state.get_all_joint_states",
    "lift.get_lift_position",
    "robot_control.get_manipulator_control_mode",
}


class FakeValue:
    def __init__(self, **fields):
        self.__dict__.update(fields)


class FakeManipulatorControlMode:
    MANIPULATOR_JOINT_POSITIONS = "MANIPULATOR_JOINT_POSITIONS"


class FakeRobotWorkMode:
    SDK = "SDK"


class FakeSDK:
    ManipulatorControlMode = FakeManipulatorControlMode
    RobotWorkMode = FakeRobotWorkMode
    RobotModeParam = FakeValue
    ManipulatorControlModeParam = FakeValue
    HeadPose = FakeValue
    LiftPosition = FakeValue


class FakeReply:
    def __init__(self, is_success=True, error_message=""):
        self.is_success = is_success
        self.error_message = error_message


class FakeClock:
    def __init__(self, start=1797427364.0):
        self.value = start

    def wall(self):
        return self.value

    def monotonic(self):
        return self.value

    def sleep(self, seconds):
        self.value += seconds


class FakeTake:
    def __init__(self, healthy=True):
        self.healthy = healthy
        self.calls = 0

    def status(self):
        self.calls += 1
        healthy = self.healthy(self.calls) if callable(self.healthy) else self.healthy
        return {"healthy": healthy, "frames": {"head": 10, "left": 10, "right": 10}}


class FakeClient:
    def __init__(self, state):
        self.arms = tuple(float(value) for value in state["q"])
        self.grips = tuple(float(value) for value in state["grips"])
        self.lift_m = float(state["lift_m"])
        self.head_pitch_rad = float(state["head_pitch_rad"])
        self.head_yaw_rad = float(state["head_yaw_rad"])
        self.serial = init65.SERIAL
        self.mode = None
        self.mode_readback_override = None
        self.calls = []
        self.exceptions = {}
        self.work_reply = FakeReply()
        self.home_reply = FakeReply()
        self.mode_reply = FakeReply()
        self.head_reply = FakeReply()
        self.lift_reply = FakeReply()
        self.home_hook = self._default_home
        self.mode_hook = None
        self.head_hook = None
        self.head_follow = True
        self.lift_hook = None
        self.lift_sample_hook = None
        self.sample_hook = None
        self.lift_schedule = DEFAULT_LIFT_SEQUENCE
        self.joint_reads = 0
        self.lift_reads = 0
        self.lift_active = False
        self._lift_queue = None
        self.system = SimpleNamespace(
            get_static_info=self._get_static_info,
            set_work_mode=self._set_work_mode,
        )
        self.robot_control = SimpleNamespace(
            homing=self._homing,
            set_manipulator_control_mode=self._set_manipulator_control_mode,
            get_manipulator_control_mode=self._get_manipulator_control_mode,
        )
        self.state = SimpleNamespace(get_all_joint_states=self._get_all_joint_states)
        self.lift = SimpleNamespace(
            get_lift_position=self._get_lift_position,
            set_lift_position=self._set_lift_position,
        )
        self.head = SimpleNamespace(set_pose=self._set_pose)

    def _record(self, name, args, kwargs):
        self.calls.append((name, args, kwargs))

    def _maybe_raise(self, name):
        error = self.exceptions.get(name)
        if error is not None:
            raise error

    def _default_home(self, _client):
        self.arms = (0.0,) * 12

    def _get_static_info(self, timeout=None):
        self._record("system.get_static_info", (), {"timeout": timeout})
        self._maybe_raise("system.get_static_info")
        return FakeValue(device_sn=self.serial)

    def _set_work_mode(self, message, timeout=None):
        self._record("system.set_work_mode", (message,), {"timeout": timeout})
        self._maybe_raise("system.set_work_mode")
        return self.work_reply

    def _homing(self, timeout=None):
        self._record("robot_control.homing", (), {"timeout": timeout})
        self._maybe_raise("robot_control.homing")
        if getattr(self.home_reply, "is_success", False) is True and self.home_hook:
            self.home_hook(self)
        return self.home_reply

    def _set_manipulator_control_mode(self, message, timeout=None):
        self._record(
            "robot_control.set_manipulator_control_mode",
            (message,),
            {"timeout": timeout},
        )
        self._maybe_raise("robot_control.set_manipulator_control_mode")
        if getattr(self.mode_reply, "is_success", False) is True:
            self.mode = message.mode
            if self.mode_hook:
                self.mode_hook(self)
        return self.mode_reply

    def _get_manipulator_control_mode(self, timeout=None):
        self._record(
            "robot_control.get_manipulator_control_mode",
            (),
            {"timeout": timeout},
        )
        self._maybe_raise("robot_control.get_manipulator_control_mode")
        readback = (
            self.mode
            if self.mode_readback_override is None
            else self.mode_readback_override
        )
        return FakeValue(mode=readback)

    def _get_all_joint_states(self, timeout=None):
        self._record("state.get_all_joint_states", (), {"timeout": timeout})
        self._maybe_raise("state.get_all_joint_states")
        self.joint_reads += 1
        if self.sample_hook:
            self.sample_hook(self, self.joint_reads)
        if self._lift_queue is not None and self._lift_queue:
            self.lift_m = self._lift_queue.popleft()
        if self.lift_active:
            self.lift_reads += 1
            if self.lift_sample_hook:
                self.lift_sample_hook(self, self.lift_reads)
        names = list(init65.REQUIRED_JOINT_KEYS) + ["lift_joint"]
        positions = [
            *self.arms,
            *self.grips,
            self.head_pitch_rad,
            self.head_yaw_rad,
            self.lift_m,
        ]
        return FakeValue(name=names, position=positions)

    def _get_lift_position(self, timeout=None):
        self._record("lift.get_lift_position", (), {"timeout": timeout})
        self._maybe_raise("lift.get_lift_position")
        return FakeValue(position=self.lift_m)

    def _set_lift_position(self, message, timeout=None):
        self._record("lift.set_lift_position", (message,), {"timeout": timeout})
        self._maybe_raise("lift.set_lift_position")
        if getattr(self.lift_reply, "is_success", False) is True:
            self.lift_active = True
            self.lift_reads = 0
            self._lift_queue = (
                deque(self.lift_schedule) if self.lift_schedule is not None else None
            )
            if self.lift_hook:
                self.lift_hook(self)
        return self.lift_reply

    def _set_pose(self, message, timeout=None):
        self._record("head.set_pose", (message,), {"timeout": timeout})
        self._maybe_raise("head.set_pose")
        if getattr(self.head_reply, "is_success", False) is True and self.head_follow:
            self.head_pitch_rad = message.pitch
            self.head_yaw_rad = message.yaw
            if self.head_hook:
                self.head_hook(self)
        return self.head_reply


def load_scene_state():
    data = json.loads(SCENE_OBSERVATION.read_text(encoding="utf-8"))
    return data["state"]


def controller_line(wall_s, action, controllers):
    stamp = datetime.fromtimestamp(wall_s, timezone.utc).strftime(
        "%Y-%m-%dT%H:%M:%S.%fZ"
    )
    joined = " ".join(controllers)
    return (
        f"{stamp} [x2robot_control_node-1] "
        "[2026-12-16 00:00:00.000|INFO|controller_manager|"
        f"evaluate_switch_result] {action} controllers: [ {joined} ]"
    )


class Harness:
    def __init__(self, state=None):
        self.clock = FakeClock()
        self.client = FakeClient(load_scene_state() if state is None else state)
        self.take = FakeTake()
        self.notes = []
        self.health_calls = 0
        self.health_error = None
        self.health_result = None
        self.log_reads = 0
        self.log_builder = None

    def note(self, event, **fields):
        self.notes.append((event, fields))

    def check_health(self):
        self.health_calls += 1
        if self.health_error is not None:
            raise self.health_error
        return self.health_result

    def read_controller_log(self):
        self.log_reads += 1
        if self.log_builder:
            return self.log_builder(self)
        return controller_line(
            self.clock.wall() + 0.01,
            "Activated",
            ALLOWED_CONTROLLERS,
        )

    def run(self):
        with (
            patch.object(init65, "_load_sdk", return_value=FakeSDK),
            patch.object(init65, "_wall_time", self.clock.wall),
            patch.object(init65, "_monotonic", self.clock.monotonic),
            patch.object(init65, "_sleep", self.clock.sleep),
            patch.object(init65, "read_controller_log", self.read_controller_log),
        ):
            return init65.initialize(
                self.client,
                self.take,
                self.note,
                self.check_health,
            )

    def event_names(self):
        return [event for event, _fields in self.notes]

    def event_fields(self, event):
        return [fields for name, fields in self.notes if name == event]


def call_names(client):
    return [name for name, _args, _kwargs in client.calls]


def calls_named(client, name):
    return [
        (args, kwargs)
        for called_name, args, kwargs in client.calls
        if called_name == name
    ]


class PureHelperTests(unittest.TestCase):
    def test_new_scene_state_requires_native_home_and_lowering(self):
        state = load_scene_state()
        arms = state["q"]
        self.assertAlmostEqual(state["lift_m"], 0.7800073027610779, places=9)
        self.assertAlmostEqual(max(abs(value) for value in arms), 0.08945560455322266, places=9)
        self.assertGreater(max(abs(value) for value in arms), init65.HOME_MAX_ARM_RAD)
        self.assertLess(max(abs(value) for value in arms), init65.START_MAX_ARM_RAD)
        self.assertLess(abs(state["lift_m"] - init65.START_LIFT_M), init65.START_LIFT_TOL_M)
        self.assertLess(max(abs(value) for value in state["grips"]), init65.EMPTY_GRIP_MAX_RAD)
        self.assertLess(abs(state["head_pitch_rad"]), init65.HEAD_READBACK_TOL_RAD)
        self.assertLess(abs(state["head_yaw_rad"]), init65.HEAD_READBACK_TOL_RAD)

    def test_controller_log_accepts_fresh_required_activation(self):
        switch_wall = 1797427364.0
        text = "\n".join([
            "unrelated controller log line",
            controller_line(switch_wall + 0.02, "Activated", ALLOWED_CONTROLLERS),
        ])
        evidence = init65.verify_controller_activation(
            text,
            switch_wall,
            checked_wall=switch_wall + 0.1,
        )
        self.assertTrue(set(init65.REQUIRED_JOINT_CONTROLLERS) <= set(evidence["activated"]))
        self.assertIn("evaluate_switch_result", evidence["evidence"])
        self.assertAlmostEqual(evidence["wall_s"], switch_wall + 0.02, places=5)

    def test_controller_log_parses_nanosecond_docker_timestamp(self):
        timestamp = init65._parse_docker_timestamp(
            "2026-12-14T08:57:02.276969112Z"
        )
        self.assertIsNotNone(timestamp)
        self.assertAlmostEqual(
            timestamp,
            datetime(2026, 12, 14, 8, 57, 2, 276969, tzinfo=timezone.utc).timestamp(),
            places=5,
        )

    def test_controller_log_rejects_stale_missing_and_deactivated(self):
        switch_wall = 1797427364.0
        cases = {
            "empty": ("", "no fresh"),
            "stale": (
                controller_line(switch_wall - 30.0, "Activated", ALLOWED_CONTROLLERS),
                "no fresh",
            ),
            "missing": (
                controller_line(
                    switch_wall + 0.01,
                    "Activated",
                    (
                        "left_arm_joint_controller",
                        "right_arm_joint_controller",
                    ),
                ),
                "missing",
            ),
            "deactivated_after": (
                "\n".join([
                    controller_line(
                        switch_wall + 0.01,
                        "Activated",
                        ALLOWED_CONTROLLERS,
                    ),
                    controller_line(
                        switch_wall + 0.02,
                        "Deactivated",
                        (
                            "left_arm_joint_controller",
                            "right_arm_joint_controller",
                            "lift_absolute_movej_controller",
                        ),
                    ),
                ]),
                "not an activation",
            ),
        }
        for name, (text, expected) in cases.items():
            with self.subTest(name=name):
                with self.assertRaisesRegex(init65.InitializationBlocked, expected):
                    init65.verify_controller_activation(
                        text,
                        switch_wall,
                        checked_wall=switch_wall + 0.1,
                    )

    def test_controller_log_reader_is_read_only_docker_logs(self):
        expected = controller_line(
            1797427364.02,
            "Activated",
            ALLOWED_CONTROLLERS,
        )
        with patch.object(
            init65.subprocess,
            "check_output",
            return_value=expected,
        ) as check_output:
            result = init65.read_controller_log()
        self.assertEqual(result, expected)
        check_output.assert_called_once_with(
            [
                "docker",
                "logs",
                "--timestamps",
                "--tail",
                "180",
                "ex001-ex001_app-1",
            ],
            stderr=init65.subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=init65.CONTROLLER_LOG_TIMEOUT_S,
        )


class SuccessfulInitializationTests(unittest.TestCase):
    def test_full_initialize_from_new_scene_snapshot(self):
        harness = Harness()
        snapshot = load_scene_state()
        result = harness.run()

        self.assertEqual(result["status"], "initialized")
        self.assertEqual(result["serial"], init65.SERIAL)
        self.assertAlmostEqual(result["initial"]["height_m"], snapshot["lift_m"], places=9)
        self.assertAlmostEqual(result["home"]["max_arm_rad"], 0.0, places=9)
        self.assertAlmostEqual(
            result["head"]["actual_pitch_rad"],
            init65.HEAD_PITCH_RAD,
            places=9,
        )
        self.assertAlmostEqual(
            result["head"]["actual_yaw_rad"],
            init65.HEAD_YAW_RAD,
            places=9,
        )
        self.assertLess(abs(result["lift"]["final_m"] - 0.500), 0.005)
        self.assertEqual(result["lift"]["stable_samples"], 3)
        self.assertLess(result["lift"]["max_arm_delta_rad"], init65.LIFT_ARM_HOLD_RAD)
        self.assertEqual(result["mode_readback"], "MANIPULATOR_JOINT_POSITIONS")
        self.assertTrue(
            set(init65.REQUIRED_JOINT_CONTROLLERS)
            <= set(result["controller"]["activated"])
        )
        self.assertGreater(result["health_checks"], 0)
        self.assertGreater(result["recording_checks"], 0)
        self.assertEqual(result["health_checks"], harness.health_calls)
        self.assertEqual(result["recording_checks"], harness.take.calls)

        names = call_names(harness.client)
        self.assertTrue(set(names) <= WRITE_CALLS | READ_CALLS)
        writes = [
            name
            for name in names
            if name in WRITE_CALLS
        ]
        self.assertEqual(
            writes,
            [
                "system.set_work_mode",
                "robot_control.homing",
                "robot_control.set_manipulator_control_mode",
                "head.set_pose",
                "lift.set_lift_position",
            ],
        )
        for write_name in WRITE_CALLS:
            self.assertEqual(names.count(write_name), 1)
        self.assertEqual(
            calls_named(harness.client, "system.set_work_mode")[0][1]["timeout"],
            init65.WORK_MODE_TIMEOUT_S,
        )
        self.assertEqual(
            calls_named(harness.client, "robot_control.homing")[0][1]["timeout"],
            init65.HOME_RPC_TIMEOUT_S,
        )
        mode_message = calls_named(
            harness.client,
            "robot_control.set_manipulator_control_mode",
        )[0][0][0]
        self.assertEqual(
            mode_message.mode,
            FakeSDK.ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS,
        )
        head_message = calls_named(harness.client, "head.set_pose")[0][0][0]
        self.assertEqual(head_message.pitch, init65.HEAD_PITCH_RAD)
        self.assertEqual(head_message.yaw, init65.HEAD_YAW_RAD)
        lift_message = calls_named(harness.client, "lift.set_lift_position")[0][0][0]
        self.assertEqual(lift_message.position, init65.TARGET_LIFT_M)

        events = harness.event_names()
        self.assertEqual(events[-1], "init_complete")
        self.assertNotIn("blocked", events)
        for expected in (
            "before",
            "stability_verified",
            "home_request",
            "home_verified",
            "mode_request",
            "mode_verified",
            "controller_verified",
            "head_request",
            "head_verified",
            "lift_request",
            "lift_readback",
            "working_height_verified",
        ):
            self.assertIn(expected, events)
        self.assertLess(events.index("home_verified"), events.index("mode_request"))
        self.assertLess(events.index("controller_verified"), events.index("head_request"))
        self.assertLess(events.index("head_verified"), events.index("lift_request"))
        self.assertLess(
            events.index("lift_request"),
            events.index("working_height_verified"),
        )
        lift_readbacks = harness.event_fields("lift_readback")
        self.assertEqual([row["stable"] for row in lift_readbacks][-3:], [1, 2, 3])
        self.assertEqual(harness.log_reads, 1)


class SafetyAndFailureTests(unittest.TestCase):
    def assert_no_writes(self, client):
        self.assertFalse(WRITE_CALLS & set(call_names(client)))

    def test_unhealthy_recording_blocks_before_any_write(self):
        harness = Harness()
        harness.take.healthy = False
        with self.assertRaisesRegex(init65.InitializationBlocked, "unhealthy during preflight"):
            harness.run()
        self.assert_no_writes(harness.client)
        self.assertEqual(harness.health_calls, 0)
        self.assertEqual(harness.event_names(), ["blocked"])
        self.assertEqual(harness.notes[0][1]["phase"], "preflight")

    def test_health_exception_propagates_before_any_write(self):
        harness = Harness()
        failure = RuntimeError("device interlock asserted")
        harness.health_error = failure
        with self.assertRaises(RuntimeError) as raised:
            harness.run()
        self.assertIs(raised.exception, failure)
        self.assert_no_writes(harness.client)
        self.assertEqual(harness.event_names(), ["blocked"])

    def test_explicit_false_health_return_blocks_before_write(self):
        harness = Harness()
        harness.health_result = False
        with self.assertRaisesRegex(init65.InitializationBlocked, "health check failed"):
            harness.run()
        self.assert_no_writes(harness.client)

    def test_start_motion_open_jaws_or_height_change_blocks_before_write(self):
        def moving_arm(client, _read_index):
            if client.joint_reads == 2:
                changed = list(client.arms)
                changed[0] += 0.012
                client.arms = tuple(changed)

        harness = Harness()
        harness.client.sample_hook = moving_arm
        with self.assertRaisesRegex(init65.InitializationBlocked, "arms moving at start"):
            harness.run()
        self.assert_no_writes(harness.client)

        open_state = load_scene_state()
        open_state["grips"] = [0.200, 0.009]
        harness = Harness(open_state)
        with self.assertRaisesRegex(init65.InitializationBlocked, "not closed/empty at start"):
            harness.run()
        self.assert_no_writes(harness.client)

        bad_height = load_scene_state()
        bad_height["lift_m"] = 0.700
        harness = Harness(bad_height)
        with self.assertRaisesRegex(init65.InitializationBlocked, "startup lift outside"):
            harness.run()
        self.assert_no_writes(harness.client)

    def test_work_mode_rejection_stops_before_homing(self):
        harness = Harness()
        harness.client.work_reply = FakeReply(False, "work mode denied")
        with self.assertRaisesRegex(init65.InitializationBlocked, "set_work_mode rejected"):
            harness.run()
        self.assertEqual(call_names(harness.client).count("system.set_work_mode"), 1)
        self.assertNotIn("robot_control.homing", call_names(harness.client))
        self.assertEqual(harness.notes[-1][0], "blocked")

    def test_homing_timeout_not_retried_and_stops_before_mode_switch(self):
        harness = Harness()
        harness.client.exceptions["robot_control.homing"] = TimeoutError(
            "homing receipt missing"
        )
        with self.assertRaisesRegex(TimeoutError, "homing receipt missing"):
            harness.run()
        names = call_names(harness.client)
        self.assertEqual(names.count("robot_control.homing"), 1)
        self.assertEqual(names.count("system.set_work_mode"), 1)
        self.assertNotIn("robot_control.set_manipulator_control_mode", names)
        self.assertNotIn("head.set_pose", names)
        self.assertNotIn("lift.set_lift_position", names)
        self.assertEqual(harness.notes[-1][1]["phase"], "homing")

    def test_homing_must_settle_at_home_without_lift_or_gripper_change(self):
        harness = Harness()
        harness.client.home_hook = None
        with self.assertRaisesRegex(init65.InitializationBlocked, "did not settle"):
            harness.run()
        self.assertEqual(call_names(harness.client).count("robot_control.homing"), 1)
        self.assertNotIn("robot_control.set_manipulator_control_mode", call_names(harness.client))

        def lift_moved_during_home(client):
            client.arms = (0.0,) * 12
            client.lift_m += 0.006

        harness = Harness()
        harness.client.home_hook = lift_moved_during_home
        with self.assertRaisesRegex(init65.InitializationBlocked, "unexpected lift movement during homing"):
            harness.run()
        self.assertNotIn("robot_control.set_manipulator_control_mode", call_names(harness.client))

        def grippers_opened_during_home(client):
            client.arms = (0.0,) * 12
            client.grips = (0.080, 0.009)

        harness = Harness()
        harness.client.home_hook = grippers_opened_during_home
        with self.assertRaisesRegex(init65.InitializationBlocked, "not empty/closed during homing"):
            harness.run()
        self.assertNotIn("robot_control.set_manipulator_control_mode", call_names(harness.client))

    def test_mode_switch_reject_or_readback_mismatch_stops_before_head(self):
        harness = Harness()
        harness.client.mode_reply = FakeReply(False, "mode denied")
        with self.assertRaisesRegex(init65.InitializationBlocked, "set_manipulator_control_mode rejected"):
            harness.run()
        self.assertNotIn("head.set_pose", call_names(harness.client))
        self.assertNotIn("lift.set_lift_position", call_names(harness.client))

        harness = Harness()
        harness.client.mode_readback_override = "OTHER_MODE"
        with self.assertRaisesRegex(init65.InitializationBlocked, "joint-mode readback mismatch"):
            harness.run()
        self.assertEqual(
            call_names(harness.client).count("robot_control.set_manipulator_control_mode"),
            1,
        )
        self.assertNotIn("head.set_pose", call_names(harness.client))

    def test_mode_switch_motion_or_stale_controller_log_blocks(self):
        def arms_move_on_switch(client):
            changed = list(client.arms)
            changed[0] += 0.020
            client.arms = tuple(changed)

        harness = Harness()
        harness.client.mode_hook = arms_move_on_switch
        with self.assertRaisesRegex(init65.InitializationBlocked, "arms moved during joint-mode switch"):
            harness.run()
        self.assertNotIn("head.set_pose", call_names(harness.client))

        harness = Harness()
        harness.log_builder = lambda state: controller_line(
            state.clock.wall() - 30.0,
            "Activated",
            ALLOWED_CONTROLLERS,
        )
        with self.assertRaisesRegex(init65.InitializationBlocked, "no fresh controller activation"):
            harness.run()
        self.assertEqual(
            call_names(harness.client).count("robot_control.set_manipulator_control_mode"),
            1,
        )
        self.assertNotIn("head.set_pose", call_names(harness.client))
        self.assertNotIn("lift.set_lift_position", call_names(harness.client))

    def test_head_rejection_or_missing_readback_stops_before_lift(self):
        harness = Harness()
        harness.client.head_reply = FakeReply(False, "head denied")
        with self.assertRaisesRegex(init65.InitializationBlocked, "head.set_pose rejected"):
            harness.run()
        self.assertEqual(call_names(harness.client).count("head.set_pose"), 1)
        self.assertNotIn("lift.set_lift_position", call_names(harness.client))

        harness = Harness()
        harness.client.head_follow = False
        with self.assertRaisesRegex(init65.InitializationBlocked, "head did not reach"):
            harness.run()
        self.assertEqual(call_names(harness.client).count("head.set_pose"), 1)
        self.assertNotIn("lift.set_lift_position", call_names(harness.client))

    def test_lift_timeout_or_rejection_is_not_retried(self):
        harness = Harness()
        harness.client.exceptions["lift.set_lift_position"] = TimeoutError(
            "lift receipt missing"
        )
        with self.assertRaisesRegex(TimeoutError, "lift receipt missing"):
            harness.run()
        names = call_names(harness.client)
        self.assertEqual(names.count("lift.set_lift_position"), 1)
        self.assertEqual(names.count("head.set_pose"), 1)
        self.assertNotIn("working_height_verified", harness.event_names())
        self.assertEqual(harness.notes[-1][0], "blocked")
        self.assertEqual(harness.notes[-1][1]["phase"], "lift")

        harness = Harness()
        harness.client.lift_reply = FakeReply(False, "lift denied")
        with self.assertRaisesRegex(init65.InitializationBlocked, "set_lift_position rejected"):
            harness.run()
        self.assertEqual(
            call_names(harness.client).count("lift.set_lift_position"),
            1,
        )
        self.assertNotIn("working_height_verified", harness.event_names())

    def test_lift_requires_three_consecutive_in_window_readbacks(self):
        harness = Harness()
        harness.client.lift_schedule = (
            0.720,
            0.620,
            0.504,
            0.5005,
            0.495,
            0.499,
            0.5002,
            0.5001,
        )
        result = harness.run()
        stable = [row["stable"] for row in harness.event_fields("lift_readback")]
        self.assertEqual(stable, [0, 0, 1, 2, 0, 1, 2, 3])
        self.assertEqual(result["lift"]["stable_samples"], 3)
        self.assertEqual(
            call_names(harness.client).count("lift.set_lift_position"),
            1,
        )

    def test_upward_motion_or_overshoot_blocks_without_retry(self):
        harness = Harness()
        harness.client.lift_schedule = (0.720, 0.727, 0.600, 0.5002, 0.5001, 0.5000)
        with self.assertRaisesRegex(init65.InitializationBlocked, "outside descending envelope"):
            harness.run()
        names = call_names(harness.client)
        self.assertEqual(names.count("lift.set_lift_position"), 1)
        self.assertNotIn("working_height_verified", harness.event_names())
        self.assertEqual(harness.notes[-1][1]["phase"], "lift_feedback")

        harness = Harness()
        harness.client.lift_schedule = (0.720, 0.490, 0.5002, 0.5001, 0.5000)
        with self.assertRaisesRegex(init65.InitializationBlocked, "outside descending envelope"):
            harness.run()
        self.assertEqual(
            call_names(harness.client).count("lift.set_lift_position"),
            1,
        )

    def test_arm_head_or_gripper_hold_violation_during_lift_blocks(self):
        def drift_arm(client, read_index):
            if read_index == 3:
                changed = list(client.arms)
                changed[0] += 0.030
                client.arms = tuple(changed)

        harness = Harness()
        harness.client.lift_sample_hook = drift_arm
        with self.assertRaisesRegex(init65.InitializationBlocked, "arms left hold during lowering"):
            harness.run()
        self.assertEqual(call_names(harness.client).count("lift.set_lift_position"), 1)
        self.assertNotIn("working_height_verified", harness.event_names())

        def drift_head(client, read_index):
            if read_index == 3:
                client.head_pitch_rad += 0.020

        harness = Harness()
        harness.client.lift_sample_hook = drift_head
        with self.assertRaisesRegex(init65.InitializationBlocked, "head left calibrated hold"):
            harness.run()
        self.assertEqual(call_names(harness.client).count("lift.set_lift_position"), 1)

        def open_gripper(client, read_index):
            if read_index == 3:
                client.grips = (0.100, 0.009)

        harness = Harness()
        harness.client.lift_sample_hook = open_gripper
        with self.assertRaisesRegex(init65.InitializationBlocked, "not empty/closed during lowering"):
            harness.run()
        self.assertEqual(call_names(harness.client).count("lift.set_lift_position"), 1)

    def test_recording_loss_during_descent_stops_without_retry(self):
        harness = Harness()

        def recording_fails_after_lift_request(_client):
            harness.take.healthy = False

        harness.client.lift_hook = recording_fails_after_lift_request
        with self.assertRaisesRegex(init65.InitializationBlocked, "unhealthy during lift_feedback"):
            harness.run()
        names = call_names(harness.client)
        self.assertEqual(names.count("lift.set_lift_position"), 1)
        self.assertNotIn("working_height_verified", harness.event_names())
        self.assertEqual(harness.notes[-1][0], "blocked")

    def test_socket_failure_during_lift_feedback_stops_without_retry(self):
        harness = Harness()

        def fail_on_third_lift_read(client, read_index):
            if read_index == 3:
                raise RuntimeError("feedback stream interrupted")

        harness.client.lift_sample_hook = fail_on_third_lift_read
        with self.assertRaisesRegex(RuntimeError, "feedback stream interrupted"):
            harness.run()
        self.assertEqual(
            call_names(harness.client).count("lift.set_lift_position"),
            1,
        )
        self.assertNotIn("working_height_verified", harness.event_names())


if __name__ == "__main__":
    unittest.main()
