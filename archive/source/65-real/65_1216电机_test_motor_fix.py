"""Offline regression tests for the EX001 motor-status compatibility fix."""
from __future__ import annotations

import copy
from dataclasses import dataclass
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parents[2]
sys.path.insert(0, str(HERE))

import motor_status_compat as compat
import restart_acceptance as restart

RUNTIME = WORKSPACE / ".tmp" / "ex001-lift-sdk" / "runtime"
VENDOR = WORKSPACE / ".tmp" / "sdk-tower" / "vendor109_verified"
SDK_STATUS = (
    WORKSPACE
    / ".tmp"
    / "prove65-motor-0715"
    / "scene-3f41f1aba027443abcdbc8150fda46c7"
    / "status.json"
)
PASSIVE = (
    WORKSPACE
    / ".tmp"
    / "prove65-motor-0715"
    / "take-3f41f1aba027443abcdbc8150fda46c7"
    / "passive.jsonl"
)
STATE_ROUTE = "/xr.sdk.State/GetAllJointStates"

sys.path.insert(0, str(RUNTIME))
sys.path.insert(0, str(VENDOR))
import grpc
import grpc._channel as grpc_channel
import x2robot.sdk as vendor_sdk


def deadline_error(details):
    state = grpc_channel._RPCState(
        [],
        None,
        None,
        grpc.StatusCode.DEADLINE_EXCEEDED,
        details,
    )
    return grpc_channel._InactiveRpcError(state)


class FakeSdkChannel:
    def __init__(self, joint_state, details="Get Timeout", code=grpc.StatusCode.DEADLINE_EXCEEDED):
        self.calls = []
        self.joint_state = joint_state
        self.details = details
        self.code = code

    def unary_unary(self, route, request_serializer=None, response_deserializer=None):
        def rpc(message, timeout=None, **kwargs):
            self.calls.append(
                {
                    "route": route,
                    "timeout": timeout,
                    "request_bytes": bytes(message),
                    "kwargs": kwargs,
                }
            )
            if route == STATE_ROUTE:
                return self.joint_state
            state = grpc_channel._RPCState(
                [],
                None,
                None,
                self.code,
                self.details,
            )
            raise grpc_channel._InactiveRpcError(state)

        return rpc


def native_client(channel):
    return SimpleNamespace(
        left_arm=vendor_sdk.LeftArmControllerStub(channel),
        right_arm=vendor_sdk.RightArmControllerStub(channel),
        left_gripper=vendor_sdk.LeftGripperControllerStub(channel),
        right_gripper=vendor_sdk.RightGripperControllerStub(channel),
        lift=vendor_sdk.LiftControllerStub(channel),
        state=vendor_sdk.StateStub(channel),
    )


def native_joint_state():
    names = [
        "left_arm_gripper",
        "left_arm_joint1",
        "left_arm_joint2",
        "left_arm_joint3",
        "left_arm_joint4",
        "left_arm_joint5",
        "left_arm_joint6",
        "lift_joint",
        "right_arm_gripper",
        "right_arm_joint1",
        "right_arm_joint2",
        "right_arm_joint3",
        "right_arm_joint4",
        "right_arm_joint5",
        "right_arm_joint6",
        "left_wheel_joint",
        "right_wheel_joint",
        "head_pitch_joint",
        "head_yaw_joint",
    ]
    values = [float(index) / 10.0 for index in range(len(names))]
    return SimpleNamespace(
        name=names,
        position=list(values),
        velocity=[0.0] * len(names),
        effort=list(values),
    )


@dataclass
class HealthyReply:
    healthy: bool

    def to_dict(self):
        return {
            "jointMotorStatus": [{"stateCode": 1}],
            "allJointsHealthy": self.healthy,
        }


class MotorCompatTests(unittest.TestCase):
    def test_vendor_stub_reproduces_original_deadline_without_network(self):
        for details in ("Get Timeout", "Deadline Exceeded"):
            with self.subTest(details=details):
                channel = FakeSdkChannel(native_joint_state(), details=details)
                client = native_client(channel)
                result = compat.read_motor_status_compat(client, timeout=1.5)
                status_calls = [call for call in channel.calls if call["route"] != STATE_ROUTE]
                self.assertEqual(len(status_calls), 5)
                self.assertEqual(len({call["route"] for call in status_calls}), 5)
                self.assertTrue(all(call["route"].endswith("/GetMotorStatus") for call in status_calls))
                self.assertTrue(all(call["request_bytes"] == b"" for call in status_calls))
                self.assertTrue(all(call["timeout"] == 1.5 for call in channel.calls))
                self.assertEqual(sum(call["route"] == STATE_ROUTE for call in channel.calls), 1)
                for device in compat.MOTOR_DEVICES:
                    item = result["native_motor_status"][device]
                    self.assertFalse(item["available"])
                    self.assertTrue(item["deadline_exceeded"])
                    self.assertEqual(item["code"], "DEADLINE_EXCEEDED")
                    self.assertEqual(item["details"], details)
                    self.assertIsNone(item["reports_all_joints_healthy"])
                    self.assertIsNone(item["data"])
                self.assertTrue(result["degraded_joint_telemetry"]["available"])
                self.assertEqual(len(result["degraded_joint_telemetry"]["names"]), 19)
                self.assertFalse(result["native_motor_status_complete"])
                self.assertFalse(result["motor_health_verified"])
                self.assertFalse(result["execution_authorized"])
                self.assertFalse(result["recovery_attempted"])
                self.assertEqual(result["retry_count"], 0)
                self.assertEqual(result["controller_changes"], [])
                forbidden = ("Set", "Reset", "Recover", "Mode", "Heartbeat", "Emergency")
                self.assertFalse(any(token in call["route"] for call in channel.calls for token in forbidden))

    def test_successful_native_status_does_not_invoke_fallback(self):
        class GoodDevice:
            def get_motor_status(self, timeout=None):
                return HealthyReply(True)

        class NeverCalledState:
            def get_all_joint_states(self, timeout=None):
                raise AssertionError("fallback should not run")

        client = SimpleNamespace(
            left_arm=GoodDevice(),
            right_arm=GoodDevice(),
            state=NeverCalledState(),
        )
        result = compat.read_motor_status_compat(
            client, timeout=1.5, devices=("left_arm", "right_arm")
        )
        self.assertTrue(result["native_motor_status_complete"])
        self.assertTrue(result["motor_health_verified"])
        self.assertIsNone(result["degraded_joint_telemetry"])
        self.assertFalse(result["execution_authorized"])

    def test_nondeadline_error_is_reported_not_reclassified_as_timeout(self):
        channel = FakeSdkChannel(
            native_joint_state(),
            details="Permission denied",
            code=grpc.StatusCode.PERMISSION_DENIED,
        )
        result = compat.read_motor_status_compat(native_client(channel), timeout=1.5)
        item = result["native_motor_status"]["left_arm"]
        self.assertFalse(item["available"])
        self.assertFalse(item["deadline_exceeded"])
        self.assertEqual(item["code"], "PERMISSION_DENIED")
        self.assertFalse(result["motor_health_verified"])


class RealEvidenceTests(unittest.TestCase):
    def test_real_status_json_reports_deadline_and_elapsed_time(self):
        summary = compat.summarize_sdk_status(SDK_STATUS)
        self.assertEqual(summary["serial"], restart.EXPECTED_SERIAL)
        self.assertTrue(summary["ok"])
        self.assertFalse(summary["busy"])
        self.assertFalse(summary["closed"])
        self.assertTrue(summary["recording_healthy"])
        self.assertEqual(summary["arms"]["left_arm"]["code"], "DEADLINE_EXCEEDED")
        self.assertEqual(summary["arms"]["right_arm"]["code"], "DEADLINE_EXCEEDED")
        self.assertEqual(summary["arms"]["left_arm"]["details"], "Deadline Exceeded")
        self.assertEqual(summary["arms"]["right_arm"]["details"], "Deadline Exceeded")
        self.assertTrue(5000.0 < summary["rpc_elapsed_ms"]["left"] < 5005.0)
        self.assertTrue(5000.0 < summary["rpc_elapsed_ms"]["right"] < 5005.0)
        self.assertIn("all_joints_healthy=True", summary["head_native_reply"])
        self.assertEqual(summary["joint_fields"], {"position": 19, "effort": 19, "velocity": 19})
        self.assertEqual(summary["telemetry_sample_count"], 24)

    def test_real_passive_evidence_separates_missing_publishers_and_protection_faults(self):
        summary = compat.analyze_passive_jsonl(PASSIVE)
        self.assertEqual(summary["source_rows"], 2554)
        for arm in ("left_arm", "right_arm"):
            interface = summary["arm_interfaces"][arm]
            self.assertTrue(interface["observed"])
            self.assertEqual(interface["publisher_sets"], [[], []])
            self.assertTrue(interface["no_publisher_at_every_observation"])
        for gripper in ("left_gripper", "right_gripper"):
            interface = summary["gripper_status_interfaces"][gripper]
            self.assertEqual(interface["publisher_sets"], [[], []])
            self.assertTrue(interface["no_publisher_at_every_observation"])
        self.assertIn("left_arm", summary["diagnostic_publisher_nodes"])
        self.assertIn("right_arm", summary["diagnostic_publisher_nodes"])
        for node in ("left_arm", "right_arm", "left_arm_gripper", "right_arm_gripper"):
            diag = summary["motor_node_diagnostics"][node]
            self.assertEqual(diag["samples"], 9)
            self.assertEqual(diag["reported_normal_samples"], 9)
            self.assertEqual(diag["level"], 0)
            self.assertEqual(diag["message"], "All motors operating normally")
            self.assertTrue(all(value == "0" for value in diag["error_values"].values()))
        blockers = {
            (item["frame_id"], item["error_code"], item["level"], item["exception"], item["count"])
            for item in summary["blocking_faults"]
        }
        self.assertEqual(
            blockers,
            {
                ("kinco_lift_waist", 307473, 3, "MotorOffline", 9),
                ("ex001_safety_controller", 262422, 3, "RecoveryTimeout", 9),
            },
        )
        all_app_codes = {item["error_code"] for item in summary["application_errors"]}
        self.assertIn(131349, all_app_codes)
        self.assertNotIn(131349, {item["error_code"] for item in summary["blocking_faults"]})
        status_pairs = {
            (item["frame_id"], item["inner_error_code"], item["exception"], item["count"])
            for item in summary["status_errors"]
        }
        self.assertIn(("kinco_lift_waist", 17, "MotorOffline", 9), status_pairs)
        self.assertIn(("ex001_safety_controller", 22, "RecoveryTimeout", 9), status_pairs)
        self.assertEqual(len(summary["robot_state_blocking"]), 1)
        state = summary["robot_state_blocking"][0]
        self.assertEqual(state["robot_state"], 6)
        self.assertEqual(state["current_control_mode"], 0)
        self.assertEqual(state["count"], 2252)
        self.assertIn("robot disconnected", state["error_msg"])
        self.assertIn("waist joint is not operational", state["error_msg"])
        self.assertEqual(summary["execution_gate"], "blocked")
        self.assertFalse(summary["execution_allowed"])
        self.assertFalse(summary["automatic_recovery_allowed"])
        self.assertFalse(summary["recovery_attempted"])

    def test_real_combined_diagnosis_distinguishes_root_causes(self):
        diagnosis = compat.diagnose_local_evidence(SDK_STATUS, PASSIVE)
        self.assertEqual(set(diagnosis["sdk_arm_rpc_deadline"]), {"left_arm", "right_arm"})
        self.assertEqual(
            set(diagnosis["arm_status_topics_without_publisher"]),
            {"left_arm", "right_arm"},
        )
        self.assertTrue({"left_arm", "right_arm"} <= set(diagnosis["vendor_nodes_reporting_normal"]))
        joined = " | ".join(diagnosis["distinct_root_causes"]["separate_protection_faults"])
        self.assertIn("307473 MotorOffline", joined)
        self.assertIn("262422 RecoveryTimeout", joined)
        self.assertIn("robot_state=6", joined)
        self.assertEqual(diagnosis["execution_gate"], "blocked")
        self.assertFalse(diagnosis["execution_allowed"])
        self.assertFalse(diagnosis["automatic_recovery_allowed"])
        self.assertFalse(diagnosis["recovery_attempted"])


def service(identifier, started_at, running=True, restart_count=0):
    return {
        "id": identifier,
        "started_at": started_at,
        "running": running,
        "restart_count": restart_count,
    }


def clear_window():
    return {
        "ok": True,
        "busy": False,
        "closed": False,
        "active_request": None,
        "pending": None,
        "requested_work": False,
        "motion_locked": False,
    }


def arm_readback(offset=0.0):
    return {"ok": True, "position": [offset + index / 100.0 for index in range(6)]}


ORIGINAL_FAULTS = [
    {
        "frame_id": "kinco_lift_waist",
        "error_code": 307473,
        "level": 3,
        "exception": "MotorOffline",
        "count": 9,
    },
    {
        "frame_id": "ex001_safety_controller",
        "error_code": 262422,
        "level": 3,
        "exception": "RecoveryTimeout",
        "count": 9,
    },
]


def restart_snapshot(instance, started_at, *, faults=None, recovery=None):
    result = {
        "services": {
            "ex001-sdk_server-1": service(instance, started_at, True, 0),
            "ex001-ex001_app-1": service("app-stable", "2026-12-16T12:00:00Z", True, 0),
            "capture-aux": service("aux-stable", "2026-12-16T12:00:00Z", True, 1),
        },
        "window": clear_window(),
        "sdk": {
            "serial": restart.EXPECTED_SERIAL,
            "left_arm": arm_readback(),
            "right_arm": arm_readback(1.0),
        },
        "protection": {
            "blocking_faults": copy.deepcopy(ORIGINAL_FAULTS if faults is None else faults),
            "robot_state_blocking": [],
        },
    }
    if recovery is not None:
        result["protection"]["explicit_recovery"] = recovery
    return result


def valid_recovery():
    return {
        "operator_verified": True,
        "authorized": True,
        "automatic": False,
        "method": "vendor_onsite_explicit_recovery",
        "cleared_fault_keys": [
            ["kinco_lift_waist", 307473, "MotorOffline"],
            ["ex001_safety_controller", 262422, "RecoveryTimeout"],
        ],
    }


class RestartAcceptanceTests(unittest.TestCase):
    def setUp(self):
        self.before = restart_snapshot("sdk-old", "2026-12-16T12:00:00Z")
        self.after = restart_snapshot("sdk-new", "2026-12-16T12:20:00Z")

    def test_only_named_sdk_instance_changes_but_faults_keep_execution_blocked(self):
        before_original = copy.deepcopy(self.before)
        after_original = copy.deepcopy(self.after)
        result = restart.evaluate_restart(self.before, self.after)
        self.assertTrue(result["restart_accepted"])
        self.assertEqual(result["changed_services"], ["ex001-sdk_server-1"])
        self.assertEqual(result["unchanged_services"], ["capture-aux", "ex001-ex001_app-1"])
        self.assertTrue(all(result["checks"].values()))
        self.assertEqual(len(result["protection"]["after_faults"]), 2)
        self.assertFalse(result["protection"]["explicitly_cleared"])
        self.assertEqual(result["execution_gate"], "blocked")
        self.assertFalse(result["execution_allowed"])
        self.assertFalse(result["automatic_recovery_allowed"])
        self.assertEqual(result["remote_commands_executed"], [])
        self.assertEqual(self.before, before_original)
        self.assertEqual(self.after, after_original)

    def test_clean_after_state_without_explicit_receipt_stays_blocked(self):
        self.after["protection"]["blocking_faults"] = []
        result = restart.evaluate_restart(self.before, self.after)
        self.assertTrue(result["restart_accepted"])
        self.assertEqual(result["protection"]["after_faults"], [])
        self.assertFalse(result["protection"]["explicitly_cleared"])
        self.assertIn("missing explicit_recovery", result["protection"]["reason"])
        self.assertEqual(result["execution_gate"], "blocked")

    def test_restart_or_automatic_action_cannot_count_as_recovery(self):
        for method, automatic in (("restart", False), ("automatic", True), ("vendor_onsite_explicit_recovery", True)):
            with self.subTest(method=method, automatic=automatic):
                receipt = valid_recovery()
                receipt["method"] = method
                receipt["automatic"] = automatic
                after = restart_snapshot(
                    "sdk-new", "2026-12-16T12:20:00Z", faults=[], recovery=receipt
                )
                result = restart.evaluate_restart(self.before, after)
                self.assertTrue(result["restart_accepted"])
                self.assertFalse(result["protection"]["explicitly_cleared"])
                self.assertEqual(result["execution_gate"], "blocked")

    def test_explicit_verified_recovery_allows_only_separate_preflight(self):
        after = restart_snapshot(
            "sdk-new",
            "2026-12-16T12:20:00Z",
            faults=[],
            recovery=valid_recovery(),
        )
        result = restart.evaluate_restart(self.before, after)
        self.assertTrue(result["restart_accepted"])
        self.assertTrue(result["protection"]["explicitly_cleared"])
        self.assertEqual(result["execution_gate"], "preflight_required")
        self.assertFalse(result["execution_allowed"])
        self.assertFalse(result["automatic_recovery_allowed"])

    def test_explicit_receipt_cannot_override_faults_still_present(self):
        after = restart_snapshot(
            "sdk-new",
            "2026-12-16T12:20:00Z",
            faults=ORIGINAL_FAULTS,
            recovery=valid_recovery(),
        )
        result = restart.evaluate_restart(self.before, after)
        self.assertTrue(result["restart_accepted"])
        self.assertFalse(result["protection"]["explicitly_cleared"])
        self.assertIn("still present", result["protection"]["reason"])
        self.assertEqual(result["execution_gate"], "blocked")
        self.assertFalse(result["execution_allowed"])

    def test_same_container_id_with_new_start_time_counts_as_new_instance(self):
        after = restart_snapshot("sdk-old", "2026-12-16T12:20:00Z")
        result = restart.evaluate_restart(self.before, after)
        self.assertTrue(result["checks"]["sdk_service_instance_changed"])
        self.assertTrue(result["checks"]["only_sdk_service_changed"])
        self.assertTrue(result["restart_accepted"])

    def test_changed_non_sdk_service_rejects_restart(self):
        self.after["services"]["ex001-ex001_app-1"]["started_at"] = "2026-12-16T12:20:01Z"
        result = restart.evaluate_restart(self.before, self.after)
        self.assertFalse(result["restart_accepted"])
        self.assertFalse(result["checks"]["only_sdk_service_changed"])
        self.assertIn("ex001-ex001_app-1", result["changed_services"])
        self.assertEqual(result["execution_gate"], "blocked")

    def test_unchanged_target_is_rejected(self):
        after = restart_snapshot("sdk-old", "2026-12-16T12:00:00Z")
        result = restart.evaluate_restart(self.before, after)
        self.assertFalse(result["checks"]["sdk_service_instance_changed"])
        self.assertFalse(result["restart_accepted"])

    def test_window_with_inflight_or_lock_is_rejected(self):
        for key, value in (("active_request", "req-1"), ("motion_locked", True), ("busy", True)):
            with self.subTest(key=key):
                before = copy.deepcopy(self.before)
                before["window"][key] = value
                result = restart.evaluate_restart(before, self.after)
                self.assertFalse(result["restart_accepted"])
                self.assertFalse(result["checks"]["before_window_idle_and_unlocked"])
        after = copy.deepcopy(self.after)
        del after["window"]["pending"]
        result = restart.evaluate_restart(self.before, after)
        self.assertFalse(result["checks"]["after_window_idle_and_unlocked"])
        self.assertIn("pending", result["windows"]["after"]["missing"])
        self.assertFalse(result["restart_accepted"])

    def test_both_arm_readbacks_must_be_finite_and_serial_must_match(self):
        after = copy.deepcopy(self.after)
        after["sdk"]["right_arm"]["position"][2] = math.nan
        result = restart.evaluate_restart(self.before, after)
        self.assertFalse(result["checks"]["after_both_arm_sdk_readback"])
        self.assertFalse(result["restart_accepted"])
        after = copy.deepcopy(self.after)
        del after["sdk"]["right_arm"]
        result = restart.evaluate_restart(self.before, after)
        self.assertFalse(result["readbacks"]["after"]["arms"]["right_arm"])
        self.assertFalse(result["restart_accepted"])
        after = copy.deepcopy(self.after)
        after["sdk"]["serial"] = "WRONG-SERIAL"
        result = restart.evaluate_restart(self.before, after)
        self.assertFalse(result["readbacks"]["after"]["serial_matches"])
        self.assertFalse(result["restart_accepted"])

    def test_real_before_evidence_is_blocked_and_needs_explicit_fault_coverage(self):
        before = copy.deepcopy(self.before)
        real = compat.analyze_passive_jsonl(PASSIVE)
        before["protection"] = {
            "blocking_faults": real["blocking_faults"],
            "robot_state_blocking": real["robot_state_blocking"],
        }
        after = restart_snapshot(
            "sdk-new", "2026-12-16T12:20:00Z", faults=[], recovery=None
        )
        receipt = valid_recovery()
        original = restart._fault_set(before["protection"])
        receipt["cleared_fault_keys"] = [
            [item["frame_id"], item["error_code"], item["exception"]] for item in original
        ]
        after["protection"]["explicit_recovery"] = receipt
        result = restart.evaluate_restart(before, after)
        self.assertTrue(result["restart_accepted"])
        self.assertEqual(len(result["protection"]["original_faults"]), 3)
        self.assertTrue(result["protection"]["explicitly_cleared"])
        self.assertEqual(result["execution_gate"], "preflight_required")
        self.assertFalse(result["execution_allowed"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
