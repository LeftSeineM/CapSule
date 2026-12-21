import shutil
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tower.recovery import DeviceStop  # noqa: E402
from tower.session import Session  # noqa: E402


def fakes(calls, tmp, fail=None):
    def rec(name, ret=None):
        def f(*a, **k):
            calls.append(name)
            if fail and fail[0] == name:
                raise RuntimeError(fail[1])
            return ret
        return f

    class Log:
        def __init__(self, path): calls.append('log_open')
        def __call__(self, *a, **k): pass
        def close(self): calls.append('log_close')

    class Film:
        def __init__(self, client, sid):
            calls.append('film')
            if fail and fail[0] == 'film':
                raise ValueError(fail[1])
            self.root = tmp
        def status(self): return {'healthy': True}
        def finish(self): calls.append('film_finish'); return {'stopped': True, 'errors': {}, 'frames': {}}

    class Lean:
        def __init__(self, owner, root, auto_record): calls.append('lean')
        def close(self): calls.append('lean_close')

    client = SimpleNamespace(close=rec('client_close'))
    entry = SimpleNamespace(
        SERIAL='SN', verify_host_identity=rec('host', {'hostname': 'h'}),
        inspect_sdk_occupancy=rec('occ', {}), assert_sdk_unoccupied=rec('unocc'),
        acquire_owner_lock=rec('lock', 'LOCK'), release_owner_lock=rec('unlock'),
        ReceiptLog=Log, start_passive_health=rec('health', (SimpleNamespace(check=lambda: None), {})),
        stop_passive_health=rec('health_stop'), write_manifest=rec('manifest'))
    return SimpleNamespace(entry=entry, init=SimpleNamespace(_assert_serial=rec('serial', 'SN')),
                           film=SimpleNamespace(Film=Film), connect=rec('connect', client), lean_cls=Lean)


class TestSession(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_open_close_order(self):
        calls = []
        with Session(self.tmp / 'run', fakes(calls, self.tmp)) as dev:
            self.assertIsNotNone(dev)
        self.assertEqual(calls[:11], ['host', 'occ', 'unocc', 'lock', 'occ', 'unocc', 'connect', 'serial',
                                      'film', 'log_open', 'health'])
        self.assertEqual(calls[12:], ['health_stop', 'log_close', 'film_finish', 'manifest',
                                      'lean_close', 'client_close', 'unlock'])
        self.assertTrue((self.tmp / 'run' / 'session.json').exists())

    def test_lock_unavailable(self):
        calls = []
        with self.assertRaises(DeviceStop) as cm:
            Session(self.tmp / 'run', fakes(calls, self.tmp, ('lock', 'exclusive owner lock unavailable'))).open()
        self.assertEqual(cm.exception.reason, 'lock_lost')
        self.assertNotIn('connect', calls)
        self.assertNotIn('unlock', calls)

    def test_midway_failure_releases(self):
        calls = []
        with self.assertRaises(DeviceStop) as cm:
            Session(self.tmp / 'run', fakes(calls, self.tmp, ('film', 'insufficient recording space'))).open()
        self.assertEqual(cm.exception.reason, 'storage_low')
        self.assertEqual(calls[-2:], ['client_close', 'unlock'])

    def test_close_continues_after_error(self):
        calls = []
        s = Session(self.tmp / 'run', fakes(calls, self.tmp, ('health_stop', 'boom')))
        s.open()
        rep = s.close()
        self.assertIn('health', rep['errors'])
        self.assertEqual(calls[-1], 'unlock')


if __name__ == '__main__':
    unittest.main()
