"""No robot connection: replay locally archived SDK JPEG payloads with a test clock."""
from pathlib import Path
from types import SimpleNamespace as Obj
import json
import pickle
import tempfile
import time
import unittest
from unittest.mock import Mock
from sdk65_recording import Take, SERIAL, RecordingError, CAMERAS

BASE = Path(__file__).resolve().parent


class Camera:
    def __init__(self, name):
        self.frame = (BASE / ("65_resume_final_empty_hold_" + name + ".jpg")).read_bytes()
        self.fail = None

    def frames(self):
        last = 0
        while True:
            time.sleep(.01)
            t = time.time_ns()
            if self.fail == "regress":
                t = last
            if self.fail == "old":
                t -= 2_000_000_000
            if self.fail == "ended":
                return
            sec, ns = divmod(t, 10**9)
            last = t
            yield Obj(data=self.frame if self.fail != "bad" else b"invalid",
                      header=Obj(stamp=Obj(sec=sec, nanosec=ns)))

    get_video_stream = frames
    get_rgb_video_stream = frames


class SessionTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.robot = Obj(head_camera=Camera("head"), left_arm_camera=Camera("left"),
                         right_arm_camera=Camera("right"), close=Mock(), system=Mock())
        self.robot.system.get_static_info.return_value = Obj(device_sn=SERIAL)

    def tearDown(self):
        self.robot.close.assert_not_called()
        self.robot.system.set_work_mode.assert_not_called()

    def test_two_takes_one_client_and_raw_integrity(self):
        for n in range(2):
            take = Take(self.robot, self.root / str(n)).start()
            time.sleep(.05)
            self.assertTrue(take.healthy())
            report = take.finish()
            self.assertTrue(report["complete"])
            self.assertFalse(take.healthy())
            for key, dev in CAMERAS.items():
                meta = take.raw / (key + "_rgb_stream_timestamps.jsonl")
                rows = [json.loads(x) for x in meta.read_bytes().splitlines()]
                self.assertEqual(len(rows), report["cameras"][key]["frames"])
                with (take.raw / (key + "_rgb_stream.pkl")).open("rb") as f:
                    for idx, row in enumerate(rows):
                        self.assertEqual(row["frame"], idx)
                        self.assertEqual(pickle.load(f), (row["wall"], getattr(self.robot, dev).frame))
                    self.assertEqual(f.read(), b"")
            with self.assertRaises(RecordingError):
                take.start()
            with self.assertRaises(FileExistsError):
                Take(self.robot, take.root).start()

    def test_invalid_serial_never_opens(self):
        self.robot.system.get_static_info.return_value = Obj(device_sn="other")
        with self.assertRaises(RecordingError):
            Take(self.robot, self.root).start()
        self.assertEqual(list(self.root.iterdir()), [])

    def fault(self, kind):
        take = Take(self.robot, self.root).start()
        self.robot.right_arm_camera.fail = kind
        self.assertTrue(take.stopped.wait(1))
        self.assertFalse(take.healthy())
        self.assertFalse(take.finish()["complete"])
        self.assertIn("right_arm", take.errors)

    def test_ended(self): self.fault("ended")
    def test_stale(self): self.fault("old")
    def test_order(self): self.fault("regress")
    def test_bad_payload(self): self.fault("bad")


if __name__ == "__main__":
    unittest.main()
