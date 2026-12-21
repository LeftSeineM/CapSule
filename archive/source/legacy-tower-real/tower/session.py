"""Open / close one live SDK session on the robot host (order copied from vendor bridge_sdk26.main).

open : verify host -> SDK unoccupied -> owner lock -> unoccupied again -> connect -> serial
       -> Film (recording) -> ReceiptLog -> passive health -> LeanRobot(auto_record=False) -> Device
close: stop health -> close receipt log -> seal recording + manifest -> lean.close -> client.close
       -> release lock. Every close step runs even if an earlier one fails.
Open failures become DeviceStop; anything already opened is released in reverse order.
Vendor modules are imported lazily (they need x2robot / ROS / `health`, only present on the robot).
"""
from __future__ import annotations

import json
import sys
import uuid
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Optional

from .device import Device, classify
from .recovery import DeviceStop

VENDOR = Path(__file__).resolve().parents[1] / 'vendor'

OPEN_STOP_RULES = (
    ('wrong host', 'sdk_error'),
    ('boot changed', 'sdk_error'),
    ('another SDK connection', 'lock_lost'),
    ('listening on 8770', 'lock_lost'),
    ('owner lock', 'lock_lost'),
    ('insufficient recording space', 'storage_low'),
)


def _open_reason(message: str) -> str:
    for sub, reason in OPEN_STOP_RULES:
        if sub in message:
            return reason
    verdict, what = classify(message, False)
    return what if verdict == 'stop' else 'sdk_error'


def _vendor_modules():
    if str(VENDOR) not in sys.path:
        sys.path.insert(0, str(VENDOR))
    import sol65_init_entry as entry   # noqa: E402
    import init65                     # noqa: E402
    import film26                     # noqa: E402
    import x2robot                    # noqa: E402
    from sdk65_lean import LeanRobot  # noqa: E402
    return SimpleNamespace(entry=entry, init=init65, film=film26,
                           connect=lambda: x2robot.connect(entry.SDK_URI, model=entry.SDK_MODEL),
                           lean_cls=LeanRobot)


class Session:
    """with Session(run_dir) as dev: ...   (dev is a tower.device.Device)"""

    def __init__(self, run_dir: Path, modules: Optional[Any] = None, reserve_gib: float = 1.0):
        self.run_dir = Path(run_dir)
        self.m = modules
        self.reserve_gib = reserve_gib
        self.sid = uuid.uuid4().hex
        self.lock = self.client = self.take = self.log = self.mon = self.lean = None
        self.device: Optional[Device] = None
        self.close_report: dict = {}

    # ---- open ------------------------------------------------------------------
    def open(self) -> Device:
        m = self.m or _vendor_modules()
        self.m = m
        e = m.entry
        self.run_dir.mkdir(parents=True, exist_ok=True)
        try:
            host = e.verify_host_identity()
            e.assert_sdk_unoccupied(e.inspect_sdk_occupancy())
            self.lock = e.acquire_owner_lock()
            e.assert_sdk_unoccupied(e.inspect_sdk_occupancy())
            self.client = m.connect()
            m.init._assert_serial(self.client)
            self.take = m.film.Film(self.client, self.sid)
            folder = Path(self.take.root)
            self.log = e.ReceiptLog(folder / 'station.jsonl')
            self.mon, temps = e.start_passive_health(folder)
            owner = SimpleNamespace(client=self.client, session=self.sid, base=folder)
            self.lean = m.lean_cls(owner, root=folder, auto_record=False)
        except DeviceStop:
            self.close()
            raise
        except Exception as exc:
            self.close()
            raise DeviceStop(_open_reason(str(exc)), str(exc)) from exc
        self.log('start', serial=e.SERIAL, session=self.sid, host=host, temperature=temps)
        self.device = Device(self.lean, take=self.take, monitor=self.mon,
                             run_dir=self.run_dir, reserve_gib=self.reserve_gib)
        (self.run_dir / 'session.json').write_text(json.dumps(
            {'session': self.sid, 'serial': e.SERIAL, 'host': host, 'take_root': str(folder)},
            ensure_ascii=False, indent=1, default=str), encoding='utf-8')
        return self.device

    # ---- close (reverse order, every step attempted) ---------------------------
    def close(self) -> dict:
        e = self.m.entry if self.m else None
        rep, errs = {}, {}

        def step(name, fn):
            try:
                out = fn()
                if out is not None:
                    rep[name] = out
            except Exception as exc:  # keep going: later steps release resources
                errs[name] = repr(exc)

        if self.mon is not None:
            step('health', lambda: e.stop_passive_health(self.mon))
        if self.log is not None:
            step('receipt_log', self.log.close)
        if self.take is not None:
            def seal():
                r = self.take.finish()
                e.write_manifest(Path(self.take.root), dict(session=self.sid, serial=e.SERIAL))
                return {'sealed': bool(r.get('stopped')) and not r.get('errors'), 'frames': r.get('frames')}
            step('recording', seal)
        if self.lean is not None:
            step('lean', self.lean.close)
        if self.client is not None:
            step('client', self.client.close)
        if self.lock is not None:
            step('lock', lambda: e.release_owner_lock(self.lock))
        self.mon = self.log = self.take = self.lean = self.client = self.lock = None
        self.close_report = {'steps': rep, 'errors': errs}
        if self.run_dir.exists():
            (self.run_dir / 'session_close.json').write_text(
                json.dumps(self.close_report, ensure_ascii=False, indent=1, default=str), encoding='utf-8')
        return self.close_report

    def __enter__(self) -> Device:
        return self.open()

    def __exit__(self, *exc) -> bool:
        self.close()
        return False
