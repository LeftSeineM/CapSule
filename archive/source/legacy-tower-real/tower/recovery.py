"""Recovery core shared by L1 skills and L2 subtasks.

Rules (tower/AGENTS.md sections 3-5):
  * Only whitelisted device conditions stop the run -> raise DeviceStop.
  * Every task deviation goes through Recovery.on_deviation(), which NEVER raises.
    It spends a per-kind budget from params.yaml; when a budget is used up it moves
    to the next strategy in fallback_order (servo -> open_loop -> restart_subtask ->
    safe_stop). Budgets are counts, not thresholds.
  * Every decision is appended to decisions.jsonl for post-run review.
"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass, field, asdict
from pathlib import Path
from typing import Optional


class DeviceStop(Exception):
    """The only exception allowed to end a run. Reason must be on the whitelist."""

    WHITELIST = frozenset({
        'sdk_error', 'bad_mode', 'controller_inactive',       # device readback
        'vendor_collision', 'force_protection', 'estop',       # device protection
        'recording_failed', 'health_failed', 'storage_low',    # L0 monitors
        'lock_lost',                                           # exclusive lock
        'command_rejected', 'receipt_pending',                 # device refused / undecided
    })

    def __init__(self, reason: str, detail: str = ''):
        if reason not in self.WHITELIST:
            raise ValueError(f'DeviceStop reason {reason!r} is not whitelisted; '
                             f'task deviations must go through Recovery.on_deviation()')
        super().__init__(f'{reason}: {detail}' if detail else reason)
        self.reason, self.detail = reason, detail


# deviation kind -> budget key in params.yaml recovery section
KIND_BUDGET = {
    'unclear': 'reobserve',          # cannot see / detection failed
    'measure_disagree': 'reobserve', # two measurements disagree -> conservative + remeasure
    'gap_small': 'servo_correct',    # finger-to-edge gap small
    'asymmetric': 'servo_correct',   # left/right imbalance
    'undertravel': 'lift_and_retry', # moved less than planned / shrinking descents
    'grasp_miss': 'regrasp',         # not held / test lift did not carry
    'seat_off': 'reseat',            # placed off target
}

# what the caller should do next
RETRY, SWITCH, RESTART, SAFE_STOP = 'retry', 'switch_strategy', 'restart_subtask', 'safe_stop'


@dataclass
class Decision:
    action: str                 # retry | switch_strategy | restart_subtask | safe_stop
    strategy: str               # strategy to use for the next attempt
    kind: str
    attempt: int                # attempt number within the current kind budget
    budget: int
    restarts: int
    detail: dict = field(default_factory=dict)


class Recovery:
    """Per-subtask recovery state. Create one per subtask run (restarts persist)."""

    def __init__(self, params: dict, subtask: str, log_dir: Optional[Path] = None):
        rec = dict(params.get('recovery', {}))
        self.order = list(rec.pop('fallback_order', ['servo', 'open_loop', 'restart_subtask', 'safe_stop']))
        if not self.order or self.order[-1] != 'safe_stop':
            self.order.append('safe_stop')
        self.max_restarts = int(rec.pop('subtask_restart', 0))
        self.budgets = {k: int(v) for k, v in rec.items()}
        self.subtask = subtask
        self.idx = 0
        self.restarts = 0
        self.used: dict[str, int] = {}
        self.log_path = Path(log_dir) / 'decisions.jsonl' if log_dir else None
        if self.log_path:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)

    @property
    def strategy(self) -> str:
        return self.order[self.idx]

    def _log(self, d: Decision) -> Decision:
        if self.log_path:
            rec = {'t': time.time(), 'subtask': self.subtask, **asdict(d)}
            with self.log_path.open('a', encoding='utf-8') as fh:
                fh.write(json.dumps(rec, ensure_ascii=False, default=str) + '\n')
        return d

    def _advance(self) -> str:
        """Move to the next strategy; handle restart_subtask accounting."""
        self.used.clear()
        self.idx = min(self.idx + 1, len(self.order) - 1)
        if self.strategy == 'restart_subtask':
            if self.restarts < self.max_restarts:
                self.restarts += 1
                self.idx = 0           # back to the first strategy after re-observing
                return RESTART
            self.idx = len(self.order) - 1
        return SAFE_STOP if self.strategy == 'safe_stop' else SWITCH

    def on_deviation(self, kind: str, **detail) -> Decision:
        """Record a task deviation and say what to do next. Never raises."""
        key = KIND_BUDGET.get(kind, 'reobserve')
        budget = self.budgets.get(key, 0)
        if self.strategy == 'safe_stop':
            return self._log(Decision(SAFE_STOP, 'safe_stop', kind, 0, budget, self.restarts, detail))
        n = self.used.get(key, 0) + 1
        if n <= budget:
            self.used[key] = n
            return self._log(Decision(RETRY, self.strategy, kind, n, budget, self.restarts, detail))
        action = self._advance()
        return self._log(Decision(action, self.strategy, kind, n, budget, self.restarts, detail))

    def on_success(self, **detail) -> None:
        """A skill step succeeded: per-kind counters reset, strategy kept."""
        self.used.clear()
        self._log(Decision('ok', self.strategy, 'ok', 0, 0, self.restarts, detail))
