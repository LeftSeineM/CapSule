"""L0 device wrapper around vendor LeanRobot / Film / passive monitor.

Every vendor error is classified into exactly one of:
  * stop      -> raise DeviceStop(<whitelisted reason>)       (tower/AGENTS.md section 3)
  * deviation -> return Outcome(ok=False, kind=<deviation kind>) for Recovery.on_deviation()
Unknown errors: if joint state is still readable the device is alive -> deviation 'unclear'
(re-observe, bounded by the recovery budget); if not readable -> stop 'sdk_error'.

Opening a live session (connect, owner lock, monitor, recording) lives in session.py.
"""
from __future__ import annotations

import json
import shutil
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Optional

from .recovery import DeviceStop

# Checked first: specific task deviations (substring -> deviation kind)
DEVIATION_RULES = (
    ('stale trajectory start', 'unclear'),
    ('gripper did not settle', 'grasp_miss'),
    ('paired phase tracking timeout', 'undertravel'),
    ('incomplete JPEG', 'unclear'),
    ('bad JPEG', 'unclear'),
    ('板面缺失', 'unclear'),
    ('轮廓不完整', 'unclear'),
    ('深度格式不符', 'unclear'),
    ('腕图尺寸不符', 'unclear'),
    ('观测面越出相机前方', 'unclear'),
)

# Whitelisted stops (substring -> DeviceStop reason)
STOP_RULES = (
    ('stopped by operator', 'estop'),
    ('latched veto', 'health_failed'),
    ('recording unavailable', 'recording_failed'),
    ('camera stream unavailable', 'recording_failed'),
    ('camera stream ended', 'recording_failed'),
    ('insufficient recording space', 'storage_low'),
    ('wrong robot serial', 'sdk_error'),
    ('identity', 'sdk_error'),
    ('work calibration changed', 'bad_mode'),
    ('lift disagreement', 'bad_mode'),
    ('SDK work mode rejected', 'command_rejected'),
    ('SDK joint mode rejected', 'command_rejected'),
    ('joint control mode is not active', 'controller_inactive'),
    ('incomplete joint feedback', 'sdk_error'),
    ('invalid joint feedback', 'sdk_error'),
    ('service is closed', 'sdk_error'),
    ('service closed', 'sdk_error'),
    ('SDK channel closed', 'receipt_pending'),
    ('sealed before reply', 'receipt_pending'),
    ('SDK session terminal', 'sdk_error'),
    ('outside vendor-safe', 'command_rejected'),
    ('owner lock', 'lock_lost'),
)


def classify(message: str, state_readable: bool) -> tuple[str, str]:
    """-> ('deviation', kind) or ('stop', reason)."""
    msg = message or ''
    for sub, kind in DEVIATION_RULES:
        if sub in msg:
            return 'deviation', kind
    for sub, reason in STOP_RULES:
        if sub in msg:
            return 'stop', reason
    return ('deviation', 'unclear') if state_readable else ('stop', 'sdk_error')


@dataclass
class Outcome:
    ok: bool
    kind: Optional[str] = None          # deviation kind when ok is False
    result: dict = field(default_factory=dict)
    message: str = ''


class Device:
    """Thin L0 facade. lean: LeanRobot-like; take: Film-like (status()); monitor: has check()."""

    def __init__(self, lean: Any, take: Any = None, monitor: Any = None,
                 run_dir: Optional[Path] = None, reserve_gib: float = 1.0,
                 disk_usage: Callable = shutil.disk_usage):
        self.lean, self.take, self.monitor = lean, take, monitor
        self.run_dir = Path(run_dir) if run_dir else None
        self.reserve = reserve_gib * 1024 ** 3
        self._disk_usage = disk_usage
        if self.run_dir:
            self.run_dir.mkdir(parents=True, exist_ok=True)

    # ---- journal -------------------------------------------------------------
    def _journal(self, event: str, **fields) -> None:
        if not self.run_dir:
            return
        row = {'t': time.time(), 'event': event, **fields}
        with (self.run_dir / 'device.jsonl').open('a', encoding='utf-8') as fh:
            fh.write(json.dumps(row, ensure_ascii=False, default=str) + '\n')

    # ---- whitelist guard (before every observe / motion) ---------------------
    def guard(self) -> None:
        if self.monitor is not None:
            try:
                self.monitor.check()
            except Exception as exc:
                raise DeviceStop('health_failed', str(exc)) from exc
        if self.take is not None:
            st = self.take.status()
            if not st.get('healthy', False):
                raise DeviceStop('recording_failed', json.dumps(st.get('errors', {}), ensure_ascii=False))
        if self.run_dir is not None and self._disk_usage(self.run_dir).free < self.reserve:
            raise DeviceStop('storage_low', str(self.run_dir))

    def _readable(self) -> bool:
        try:
            self.lean.state_payload()
            return True
        except Exception:
            return False

    def state(self) -> dict:
        try:
            return self.lean.state_payload()
        except Exception as exc:
            verdict, what = classify(str(exc), False)
            if verdict == 'stop':
                raise DeviceStop(what, str(exc)) from exc
            raise DeviceStop('sdk_error', str(exc)) from exc

    def _from_error(self, message: str, readable: bool, result: Optional[dict] = None) -> Outcome:
        verdict, what = classify(message, readable)
        self._journal('error', verdict=verdict, what=what, message=message, readable=readable)
        if verdict == 'stop':
            raise DeviceStop(what, message)
        return Outcome(False, what, result or {}, message)

    # ---- operations ------------------------------------------------------------
    def observe(self, views=None) -> Outcome:
        self.guard()
        try:
            r = self.lean.observe(views)
        except DeviceStop:
            raise
        except Exception as exc:
            return self._from_error(str(exc), self._readable())
        errs = r.get('errors') or {}
        if errs:
            msg = '; '.join(f'{k}: {v}' for k, v in errs.items())
            verdict, what = classify(msg, True)
            if verdict == 'stop':
                self._journal('error', verdict=verdict, what=what, message=msg, readable=True)
                raise DeviceStop(what, msg)
            self._journal('observe_partial', errors=errs)
            return Outcome(False, 'unclear', r, msg)
        self._journal('observe', views=views)
        return Outcome(True, None, r)

    def execute(self, command: dict) -> Outcome:
        self.guard()
        try:
            r = self.lean.execute(command)
        except DeviceStop:
            raise
        except Exception as exc:
            return self._from_error(str(exc), self._readable())
        if r.get('ok'):
            self._journal('execute', kind=r.get('kind'), elapsed_s=r.get('elapsed_s'))
            return Outcome(True, None, r)
        readable = 'state_after_error' in r or ('state_error' not in r and self._readable())
        return self._from_error(str(r.get('error', '')), readable, r)

    def stop(self) -> None:
        try:
            self.lean.stop()
        finally:
            self._journal('stop')

    def close(self) -> dict:
        report = {}
        try:
            report = self.lean.close() or {}
        finally:
            self._journal('close', report=report)
        return report
