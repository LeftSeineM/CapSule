"""Offline tests for the launchable entry, evidence capture, and local launcher."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import init65
import run_init65
import sol65_init_entry as entry
import verify_live


class EvidenceTests(unittest.TestCase):
    def test_native_motor_timeouts_are_separate_and_not_inferred(self):
        diagnostics = {
            "sdk_version": "1.0.9",
            "rpc_times": {
                "head": [10.0, 10.1],
                "dynamic": [10.1, 10.103],
                "mode": [10.103, 10.104],
                "left": [10.104, 12.105],
                "right": [12.105, 14.106],
            },
            "head": "all_joints_healthy=True",
            "dynamic": "RobotDynamicInfo(power_status=PowerStatus(value=18.0))",
            "mode_error": "StatusCode.INVALID_ARGUMENT details = \"Control mode is not set\"",
            "left_error": "StatusCode.DEADLINE_EXCEEDED details = \"Deadline Exceeded\"",
            "right_error": "StatusCode.DEADLINE_EXCEEDED details = \"Deadline Exceeded\"",
            "methods": ["get_end_pose", "get_motor_status"],
            "joint_fields": {"position": 19},
            "effort_names": ["left_arm_joint1"],
            "client_cleanup": ["close"],
        }
        structured = entry.structured_native_diagnostics(diagnostics)
        self.assertEqual(structured["head_motor_status"]["outcome"], "success")
        self.assertEqual(structured["left_arm_motor_status"]["outcome"], "timeout")
        self.assertEqual(structured["right_arm_motor_status"]["outcome"], "timeout")
        self.assertEqual(
            structured["left_arm_motor_status"]["inference"],
            "native call timed out; no thermal or health conclusion inferred",
        )
        self.assertEqual(
            structured["manipulator_mode_getter"]["outcome"],
            "unavailable",
        )
        self.assertIn("not interpreted as thermal or health", structured["critical_notice"])

    def test_capture_frames_hashes_and_validates_payloads(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            now = time.time()
            jpeg = b"\xff\xd8real-jpeg-payload\xff\xd9"
            depth = b"\x00" * 12 + b"\x89PNG\r\n\x1a\n" + b"depth"

            def frame(data):
                stamp_s = time.time()
                return SimpleNamespace(
                    data=data,
                    header=SimpleNamespace(
                        stamp=SimpleNamespace(
                            sec=int(stamp_s),
                            nanosec=int((stamp_s - int(stamp_s)) * 1e9),
                        )
                    ),
                )

            client = SimpleNamespace(
                head_camera=SimpleNamespace(
                    get_rgb_image=lambda timeout=None: frame(jpeg),
                    get_depth_image=lambda timeout=None: frame(depth),
                ),
                left_arm_camera=SimpleNamespace(
                    get_raw_image=lambda timeout=None: frame(jpeg)
                ),
                right_arm_camera=SimpleNamespace(
                    get_raw_image=lambda timeout=None: frame(jpeg)
                ),
            )
            captured = entry.capture_frames(client, root, "sample")
            self.assertEqual(set(captured), {"head", "depth", "left", "right"})
            self.assertEqual(captured["depth"]["payload_start"], 12)
            self.assertEqual(captured["head"]["payload_start"], 0)
            self.assertEqual(
                captured["head"]["sha256"],
                hashlib.sha256(jpeg).hexdigest(),
            )
            self.assertEqual((root / "sample_depth.bin").read_bytes(), depth)
            self.assertTrue(all(item["format_ok"] for item in captured.values()))
            self.assertTrue(all(0 <= item["age_s"] < 0.5 for item in captured.values()))
            self.assertGreater(now, 0)

    def test_capture_rejects_stale_frame(self):
        with TemporaryDirectory() as temporary:
            stale = time.time() - 1.0

            def stale_frame():
                return SimpleNamespace(
                    data=b"\xff\xd8x\xff\xd9",
                    header=SimpleNamespace(
                        stamp=SimpleNamespace(
                            sec=int(stale),
                            nanosec=int((stale - int(stale)) * 1e9),
                        )
                    ),
                )

            client = SimpleNamespace(
                head_camera=SimpleNamespace(
                    get_rgb_image=lambda timeout=None: stale_frame(),
                    get_depth_image=lambda timeout=None: stale_frame(),
                ),
                left_arm_camera=SimpleNamespace(
                    get_raw_image=lambda timeout=None: stale_frame()
                ),
                right_arm_camera=SimpleNamespace(
                    get_raw_image=lambda timeout=None: stale_frame()
                ),
            )
            with self.assertRaisesRegex(entry.EntryBlocked, "stale head frame"):
                entry.capture_frames(client, Path(temporary), "bad")

    def test_passive_summary_counts_samples_without_claiming_native_health(self):
        with TemporaryDirectory() as temporary:
            path = Path(temporary) / "passive.jsonl"
            rows = [
                {
                    "event": "sample",
                    "topic": "/robot_state",
                    "message": {
                        "robot_state": 0,
                        "error_msg": "",
                        "current_control_mode": 0,
                    },
                },
                {
                    "event": "sample",
                    "topic": "/application/status_code",
                    "message": {
                        "domain": 4,
                        "unit": 177,
                        "state_code": 2,
                        "error_code": [],
                    },
                },
                {
                    "event": "sample",
                    "topic": "/application/error_codes",
                    "message": {
                        "error_codes": [
                            {"error_code": 131349, "level": 2, "exception": ""}
                        ]
                    },
                },
                {
                    "event": "sample",
                    "topic": "/diagnostics",
                    "message": {
                        "status": [{
                            "hardware_id": "left_arm",
                            "name": "left_arm: Motor Status",
                            "values": [
                                {"key": "Error Count", "value": "0"},
                                {"key": "Warning Count", "value": "0"},
                                {"key": "left_arm_joint1_error_code", "value": "0"},
                                {"key": "left_arm_joint1_temp", "value": "36"},
                            ],
                        }]
                    },
                },
            ]
            path.write_text(
                "\n".join(json.dumps(row) for row in rows) + "\n",
                encoding="utf-8",
            )
            summary = entry.summarize_passive(path)
            self.assertTrue(summary["available"])
            self.assertEqual(summary["passive_motor_status_observations"], 1)
            self.assertEqual(summary["passive_motor_nonclean_observations"], 0)
            self.assertEqual(summary["robot_state_triples"][0]["robot_state"], "0")
            self.assertIn("Passive ROS", summary["scope"])

    def test_manifest_hashes_every_payload_but_not_itself(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / "a.txt").write_text("alpha", encoding="utf-8")
            (root / "b.json").write_text("{\"beta\": 1}", encoding="utf-8")
            manifest = entry.write_manifest(root, {"run_id": "fixture"})
            self.assertEqual(set(manifest["files"]), {"a.txt", "b.json"})
            self.assertNotIn("manifest.json", manifest["files"])
            self.assertEqual(
                manifest["files"]["a.txt"]["sha256"],
                hashlib.sha256(b"alpha").hexdigest(),
            )
            on_disk = json.loads((root / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(on_disk["run_id"], "fixture")


class LauncherTests(unittest.TestCase):
    def test_manifest_validation_rejects_path_traversal_and_bad_hash(self):
        valid = {
            "files": {
                "setup.jsonl": {"bytes": 1, "sha256": "a" * 64},
            }
        }
        self.assertEqual(set(run_init65.validate_manifest(valid)), {"setup.jsonl"})
        for name in ("../escape", "sub/file", "C:\\escape", "bad name"):
            invalid = {
                "files": {
                    name: {"bytes": 1, "sha256": "a" * 64},
                }
            }
            with self.subTest(name=name):
                with self.assertRaisesRegex(ValueError, "unsafe manifest filename"):
                    run_init65.validate_manifest(invalid)
        with self.assertRaisesRegex(ValueError, "invalid manifest hash"):
            run_init65.validate_manifest({
                "files": {"setup.jsonl": {"bytes": 1, "sha256": "bad"}}
            })

    def test_entry_cli_defaults_to_initialize_and_passes_preflight_mode(self):
        with patch.object(entry, "run_entry", return_value=0) as run_entry:
            self.assertEqual(entry.main(["--run-id", "fixture-run"]), 0)
            run_entry.assert_called_once_with("initialize", "fixture-run")
        with patch.object(entry, "run_entry", return_value=0) as run_entry:
            self.assertEqual(
                entry.main(["--mode", "preflight", "--run-id", "fixture-pre"]),
                0,
            )
            run_entry.assert_called_once_with("preflight", "fixture-pre")

    def test_init65_required_control_methods_are_exact(self):
        self.assertEqual(
            {f"{owner}.{method}" for owner, method in entry.CONTROL_WRITE_METHODS},
            {
                "system.set_work_mode",
                "robot_control.homing",
                "robot_control.set_manipulator_control_mode",
                "head.set_pose",
                "lift.set_lift_position",
            },
        )
        self.assertEqual(init65.SERIAL, "CONFIGURE_DEVICE_SERIAL")


class LiveVerifierTests(unittest.TestCase):
    def test_status_and_frame_hash_checks(self):
        session = "a" * 32
        status = {
            "ok": True,
            "serial": "CONFIGURE_DEVICE_SERIAL",
            "session": session,
            "busy": False,
            "closed": False,
            "recording": {
                "healthy": True,
                "frames": {"head": 10, "left": 10, "right": 10},
            },
        }
        self.assertEqual(
            verify_live.verify_status(status, session),
            {"head": 10, "left": 10, "right": 10},
        )
        status["recording"]["healthy"] = False
        with self.assertRaisesRegex(verify_live.VerificationError, "unhealthy"):
            verify_live.verify_status(status, session)

    def test_state_stability_ignores_tiny_jitter_and_rejects_motion(self):
        base = {
            "q": [0.01] * 12,
            "grips": [0.009, 0.008],
            "lift_m": 0.780007,
            "head_pitch_rad": 0.0001,
            "head_yaw_rad": 0.0001,
        }
        moved = json.loads(json.dumps(base))
        moved["q"][0] += 0.020
        with self.assertRaisesRegex(verify_live.VerificationError, "arms not stable"):
            verify_live.check_stability([{"state": base}, {"state": moved}])


if __name__ == "__main__":
    unittest.main()
