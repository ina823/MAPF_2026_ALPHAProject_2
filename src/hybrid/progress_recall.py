"""Progress-aware recall guard -- DEV opt-in (rule ``progress-recall-v0``).

Plugged into ``run_global_hybrid_episode(recall_guard=...)``. It is consulted
only AFTER the unchanged ``MonitorRearmConfig`` checks (absolute call limit =
``max_cbs_calls``, cumulative CBS time budget, cooldown, same-S_t) have passed,
and it can only ADD a refusal. It never moves a robot and never touches the
planner, Path Guard, outside-agent constraints or the SAFE_STOP behaviour.

Progress measure (anti-oscillation by construction)
    potential(S) = sum over agents of the true BFS goal distance on the static
    grid (robots ignored). A recall shows PROGRESS iff potential(S_now) is
    strictly lower than the BEST (minimum) potential observed at any earlier
    CBS call trigger. Hence
      * moving back and forth / repeating a state never refreshes the budget
        (it cannot beat the best-so-far value twice with the same states);
      * an agent leaving its goal raises the potential, so a goal-count that
        stays equal or even rises while another robot is pushed off its goal
        is not mistaken for progress;
      * goals reached / lost since the last call are recorded as evidence only.

Budget rule
    The first call has no earlier evidence and counts as a no-progress call.
    A call without progress increments ``no_progress_streak``; a call with
    progress resets it to 0.
    Refuse with RECALL_NO_PROGRESS_LIMIT when this call would make the streak
    exceed ``max_no_progress_calls``. With max_no_progress_calls = 2 and no
    progress ever, at most 2 calls are made -- the old fixed-2 baseline.

Event identity
    event key = (trigger reason, sorted agents of the trigger's group). For a
    FULL_REPEAT trigger (no group) the key is (reason, agents NOT at their goal
    at the trigger): a whole-state repeat with the same unfinished agents is the
    same event; once an agent arrives it is a new one. (v0 draft used "all
    agents", which made every Global FULL trigger one event -- fixed 2026-12-07
    after the WH16-A pilot.) The same key
    may start at most ``max_calls_per_event`` CBS requests
    (RECALL_SAME_EVENT_LIMIT); a different group is treated as a new event.
    KNOWN LIMIT: identity is by agent set only -- the same pair stuck in a
    different place counts as the same event (conservative: refuses more).

No defaults: every limit is passed explicitly (DEV values, not agreed).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any, Dict, Mapping, Optional

import numpy as np

from src.il.nav_hint import bfs_dist

RULE_VERSION = "progress-recall-v0"
RECALL_NO_PROGRESS_LIMIT = "RECALL_NO_PROGRESS_LIMIT"
RECALL_SAME_EVENT_LIMIT = "RECALL_SAME_EVENT_LIMIT"


def _pos_int(name, v):
    if isinstance(v, bool) or not isinstance(v, int) or v < 1:
        raise ValueError(f"{name} must be an int >= 1 (DEV value, no default), got {v!r}")
    return v


@dataclass(frozen=True)
class ProgressRecallConfig:
    max_no_progress_calls: int
    max_calls_per_event: int
    # v1 opt-in: a recall WITH verified progress (potential strictly below the
    # best so far) clears the per-event counts, so a pair that keeps deadlocking
    # while the fleet still progresses is not cut off. The absolute cap, the
    # no-progress streak, time budget and same-state check are unchanged.
    event_reset_on_progress: bool = False

    def __post_init__(self):
        _pos_int("max_no_progress_calls", self.max_no_progress_calls)
        _pos_int("max_calls_per_event", self.max_calls_per_event)
        if not isinstance(self.event_reset_on_progress, bool):
            raise ValueError("event_reset_on_progress must be a bool")


class ProgressAwareRecallGuard:
    """Stateful per episode; ``reset`` is called by the Runner."""

    def __init__(self, config: ProgressRecallConfig):
        if not isinstance(config, ProgressRecallConfig):
            raise ValueError("config must be a ProgressRecallConfig")
        self.config = config
        self._dist = None
        self._goals = None
        self.reset(None, None)

    # -- Runner protocol ------------------------------------------------------
    def reset(self, goals: Optional[Mapping], grid):
        self._goals = None if goals is None else {int(a): (int(g[0]), int(g[1])) for a, g in goals.items()}
        self._dist = None
        if goals is not None and grid is not None:
            g = np.array(grid, dtype=np.int64, copy=True)
            self._dist = {a: bfs_dist(g, cell) for a, cell in self._goals.items()}
        self.best_potential: Optional[int] = None
        self.last_at_goal: Optional[frozenset] = None
        self.no_progress_streak = 0
        self.event_counts: Dict[tuple, int] = {}
        self.evaluations: list = []
        self.committed: list = []

    def potential(self, positions: Mapping) -> int:
        total = 0
        for a, p in positions.items():
            d = int(self._dist[int(a)][int(p[0]), int(p[1])])
            if d < 0:
                raise ValueError(f"agent {a} at {p} cannot reach its goal on the static grid")
            total += d
        return total

    @staticmethod
    def event_key(record: Mapping, unfinished_agents) -> tuple:
        reason = record.get("reason", "TRIGGER_FULL_REPEAT")
        ev = record.get("extra_event") or {}
        group = ev.get("group") if isinstance(ev, Mapping) else None
        agents = tuple(sorted(int(a) for a in (group if group else unfinished_agents)))
        return (str(reason), agents)

    def evaluate(self, t: int, positions: Mapping, record: Mapping, n_calls: int) -> Dict[str, Any]:
        pos = {int(a): (int(p[0]), int(p[1])) for a, p in positions.items()}
        pot = self.potential(pos)
        at_goal = frozenset(a for a, p in pos.items() if p == self._goals[a])
        first = self.best_potential is None
        progress = (not first) and pot < self.best_potential
        streak_after = 0 if progress else self.no_progress_streak + 1
        key = self.event_key(record, sorted(a for a in pos if a not in at_goal))
        reset = bool(progress and self.config.event_reset_on_progress)
        event_calls_before = 0 if reset else self.event_counts.get(key, 0)
        refusal = None
        if streak_after > self.config.max_no_progress_calls:
            refusal = RECALL_NO_PROGRESS_LIMIT
        elif event_calls_before >= self.config.max_calls_per_event:
            refusal = RECALL_SAME_EVENT_LIMIT
        ev = {
            "t": int(t),
            "rule_version": RULE_VERSION,
            "cbs_calls_before": int(n_calls),
            "potential": pot,
            "best_potential_before": self.best_potential,
            "progress": bool(progress),
            "first_call": bool(first),
            "no_progress_streak_before": self.no_progress_streak,
            "no_progress_streak_after": streak_after,
            "at_goal": sorted(at_goal),
            "new_at_goal": [] if self.last_at_goal is None else sorted(at_goal - self.last_at_goal),
            "lost_goal": [] if self.last_at_goal is None else sorted(self.last_at_goal - at_goal),
            "event_key": [key[0], list(key[1])],
            "event_calls_before": event_calls_before,
            "event_counts_reset": reset,
            "refusal": refusal,
        }
        self.evaluations.append(ev)
        return ev

    def commit(self, ev: Mapping):
        """Called by the Runner only when the CBS request actually starts."""
        if ev.get("refusal") is not None:
            raise ValueError("a refused evaluation cannot be committed")
        pot = ev["potential"]
        self.best_potential = pot if self.best_potential is None else min(self.best_potential, pot)
        self.no_progress_streak = ev["no_progress_streak_after"]
        self.last_at_goal = frozenset(ev["at_goal"])
        key = (ev["event_key"][0], tuple(ev["event_key"][1]))
        if ev.get("event_counts_reset"):
            self.event_counts = {}
        self.event_counts[key] = self.event_counts.get(key, 0) + 1
        self.committed.append(dict(ev))

    def describe(self) -> Dict[str, Any]:
        return {"rule_version": RULE_VERSION, "config": asdict(self.config),
                "evaluations": list(self.evaluations), "committed": len(self.committed)}
