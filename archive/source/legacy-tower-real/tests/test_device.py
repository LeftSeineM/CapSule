import shutil
import sys
import tempfile
import unittest
from collections import namedtuple
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tower.device import Device, classify  # noqa: E402
from tower.recovery import DeviceStop  # noqa: E402

Usage = namedtuple('Usage', 'total used free')


class FakeLean:
    def __init__(self, exec_result=None, observe_result=None, observe_exc=None, readable=True):
        self.exec_result = exec_result or {'ok': True, 'kind': 'segment'}
        self.observe_result = observe_result or {'ok': True, 'frames': {}, 'errors': {}}
        self.observe_exc, self.readable = observe_exc, readable

    def state_payload(self):
        if not self.readable:
            raise RuntimeError('incomplete joint feedback: x')
        return {'q': [0.0] * 12}

    def observe(self, views=None):
        if self.observe_exc:
            raise self.observe_exc
        return self.observe_result

    def execute(self, command):
        return self.exec_result

    def stop(self):
        pass

    def close(self):
        return {'ok': True}


class Take:
    def __init__(self, healthy=True):
        self.h = healthy

    def status(self):
        return {'healthy': self.h, 'errors': {} if self.h else {'head': 'gone'}}


class Mon:
    def __init__(self, ok=True):
        self.ok = ok

    def check(self):
        if not self.ok:
            raise RuntimeError('ros topic stale')


def err(msg, readable=True):
    r = {'ok': False, 'error': msg}
    r['state_after_error' if readable else 'state_error'] = {}
    return r


class TestClassify(unittest.TestCase):
    def test_table(self):
        self.assertEqual(classify('stale trajectory start; observe and plan again', True), ('deviation', 'unclear'))
        self.assertEqual(classify('gripper did not settle before timeout', True), ('deviation', 'grasp_miss'))
        self.assertEqual(classify('paired phase tracking timeout with load retained', True), ('deviation', 'undertravel'))
        self.assertEqual(classify('板面缺失或不唯一', True), ('deviation', 'unclear'))
        self.assertEqual(classify('stopped by operator', True), ('stop', 'estop'))
        self.assertEqual(classify('latched veto', True), ('stop', 'health_failed'))
        self.assertEqual(classify('work calibration changed', True), ('stop', 'bad_mode'))
        self.assertEqual(classify('something new', True), ('deviation', 'unclear'))
        self.assertEqual(classify('something new', False), ('stop', 'sdk_error'))


class TestDevice(unittest.TestCase):
    def test_ok(self):
        self.assertTrue(Device(FakeLean()).execute({'kind': 'segment'}).ok)

    def test_deviation_returns(self):
        o = Device(FakeLean(exec_result=err('gripper did not settle before timeout'))).execute({})
        self.assertEqual((o.ok, o.kind), (False, 'grasp_miss'))

    def test_stop_raises(self):
        with self.assertRaises(DeviceStop) as cm:
            Device(FakeLean(exec_result=err('stopped by operator'))).execute({})
        self.assertEqual(cm.exception.reason, 'estop')

    def test_unknown_unreadable_stops(self):
        with self.assertRaises(DeviceStop) as cm:
            Device(FakeLean(exec_result=err('weird', readable=False))).execute({})
        self.assertEqual(cm.exception.reason, 'sdk_error')

    def test_observe_partial_is_unclear(self):
        lean = FakeLean(observe_result={'ok': True, 'frames': {}, 'errors': {'left': 'incomplete JPEG'}})
        self.assertEqual(Device(lean).observe().kind, 'unclear')

    def test_observe_perception_error(self):
        self.assertEqual(Device(FakeLean(observe_exc=ValueError('夹中物体轮廓不完整'))).observe().kind, 'unclear')

    def test_guard_monitor_and_take(self):
        with self.assertRaises(DeviceStop) as cm:
            Device(FakeLean(), monitor=Mon(False)).observe()
        self.assertEqual(cm.exception.reason, 'health_failed')
        with self.assertRaises(DeviceStop) as cm:
            Device(FakeLean(), take=Take(False)).execute({})
        self.assertEqual(cm.exception.reason, 'recording_failed')

    def test_guard_storage_and_journal(self):
        d = tempfile.mkdtemp()
        try:
            dev = Device(FakeLean(exec_result=err('stale trajectory start')), run_dir=Path(d),
                         disk_usage=lambda p: Usage(10, 0, 10 * 1024 ** 3))
            self.assertEqual(dev.execute({}).kind, 'unclear')
            self.assertIn('stale trajectory start', (Path(d) / 'device.jsonl').read_text(encoding='utf-8'))
            low = Device(FakeLean(), run_dir=Path(d), disk_usage=lambda p: Usage(10, 0, 1))
            with self.assertRaises(DeviceStop) as cm:
                low.execute({})
            self.assertEqual(cm.exception.reason, 'storage_low')
        finally:
            shutil.rmtree(d, ignore_errors=True)


if __name__ == '__main__':
    unittest.main()
