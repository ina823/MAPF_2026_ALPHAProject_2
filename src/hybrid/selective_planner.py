"""Selective Hybrid planner wrapper for the EXISTING Global Hybrid Runner — DRAFT, Mock-verified.

Status: rule ``selective-planner-v0``. Opt-in only. Nothing in the default
runtime constructs it: ``run_global_hybrid_episode``, ``common_runner``,
the baselines and every existing script are unchanged. It plugs into the
Runner's existing injection points:

    monitor        = ShadowMonitor(DeadlockMonitor())          # records S_{t-1}, intended
    planner        = SelectivePlanner(global_planner, monitor, SelectiveConfig(...))
    path_validator = SelectivePathValidator(planner)

DEFAULT (``ladder == ("G",)``, the v0 rule LADDER_UNTIL_OUTSIDE_POLICY_VERIFIED)
    The Global planner is called exactly once with the Runner's own argument
    objects and its result object is returned as-is. The validator delegates
    to the real ``PathGuardValidator`` unchanged. The Selective analysis is
    recorded only (like Shadow). Episode results equal plain Global.

OPT-IN (``ladder`` containing "L0" / "L1", e.g. ("L0", "L1", "G"))
    Requires an explicit ``TriggerBudget`` (no default numbers: PENDING),
    ``acknowledge_unverified_outside_policy=True`` (P1-P5 are NOT resolved;
    ``decide_selective`` v0 still says GLOBAL and that decision is recorded,
    not changed), and:
      * a ``subset_planner`` that is either ``test_only`` (Mock) or EXACTLY
        ``subset_cbs_adapter.SubsetCbsPlanner`` together with
        ``allow_real_subset_cbs=True``. Any other non-``test_only`` subset
        planner is refused (PENDING:REAL_SUBSET_CBS). Real Runner E2E (DEV
        scenarios only, not a held-out evaluation) is recorded in
        docs/selective_real_e2e_checkpoint_20261113.md; an outside agent that was
        still moving before the Trigger has NOT been verified in a real run.
      * a Global planner that accepts ``timeout_ms``: ``test_only`` (Mock) or
        EXACTLY ``subset_cbs_adapter.BoundedGlobalCbsPlanner``. The plain
        ``CbsRuntimePlanner`` (whole-second ``timeout_sec`` per object) is
        refused for the ladder. Per CBS_REQUEST:

      1. WFG from the Trigger step's S_{t-1} + intended (ShadowMonitor);
         decision / groups / prechecks on S_t (= the planner's arguments,
         cross-checked against the Monitor's S_t).
      2. L0 = union of WFG groups; L1 = L0 + outside agents standing on an
         L0 goal (one expansion level; closure is PENDING). A level whose
         group is empty, equals all agents, equals the previous level, has a
         goal occupied by an outside agent or a goal unreachable with outside
         agents held (BFS) is SKIPPED before any CBS call.
      3. The remaining levels (always ending in G) run through
         ``selective_safety.next_ladder_step`` (agreed P5): no_solution /
         timeout -> next level while attempts and time remain; invalid_path,
         full-check failure -> SAFE_STOP; input_error / solver_error /
         unknown -> SAFE_STOP (UNAGREED_STATUS). Every attempt's latency,
         failed ones included, is charged; each call gets
         ``min(level timeout, remaining)``.
      4. A group success is composed with outside agents held at S_t by
         ``selective_compose.compose_selective_plan`` (group goal rule via
         Path Guard's own functions, all-agent map/vertex/edge/length).
         A G success must pass the real Path Guard.
      5. The returned result carries the SUMMED latency of all attempts,
         so the Runner's episode-level budget sees failed attempts too.
         A SAFE_STOP returns a non-success status, which the Runner's
         boundary refuses -> SAFE_STOP with no move.
      6. Budget compliance (2026-11-13): an attempt whose measured latency
         exceeds the ``timeout_ms`` it was granted, or is unknown, is never
         executed even if it says ``success``: it is recorded with
         ``raw_status`` = what the planner said and handed to the ladder as
         ``timeout`` (BUDGET_OVERRUN / BUDGET_UNVERIFIABLE). The overrun is
         charged. As a second guard, EXECUTE is refused when the summed
         latency exceeds ``total_time_ms`` (TIME_BUDGET_OVERRUN).

Execution, expected/actual over ALL agents (outside WAIT included) and
IL_RESUME stay in the unchanged Runner (CBS_EXEC / IL_RESUME).

Mock vs real: every attempt records ``planner_kind`` ("MOCK" for a
``test_only`` planner) and ``solver_invoked`` (None for Mock; for a real
planner True only if its own call record says the CBS chain was entered).
``real_subset_cbs_called`` / ``real_global_cbs_called`` become True only
from such a real record -- never from a Mock. A Mock success is never
evidence that a real subset CBS succeeds.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Callable, Optional

import numpy as np

from src.hybrid.cbs_runtime_bridge import PathGuardValidator
from src.hybrid.replan_boundary import CBS_STATUSES
from src.hybrid.selective_compose import SelectiveFullPathValidator, compose_selective_plan
from src.hybrid.selective_decision import SelectiveDecision, decide_selective
from src.hybrid.selective_safety import (
    ACTION_CALL,
    ACTION_EXECUTE,
    LADDER_UNTIL_OUTSIDE_POLICY_VERIFIED,
    LEVEL_GLOBAL,
    Attempt,
    TriggerBudget,
    expansion_candidates,
    l0_union_group,
    next_ladder_step,
)
from src.hybrid.selective_groups import (
    GROUP_PACKING,
    GROUP_POLICIES,
    GROUP_TRIGGER,
    GROUP_UNION,
    expand_with_blockers,
    group_key,
    priority_order,
    trigger_component,
)
from src.hybrid.selective_shadow import ShadowMonitor
from src.hybrid.subset_cbs_adapter import BoundedGlobalCbsPlanner, SubsetCbsPlanner
from src.hybrid.wfg import WfgResult, build_wfg
from src.il.nav_hint import bfs_dist

PLANNER_RULE_VERSION = "selective-planner-v0"
LEVEL_L0, LEVEL_L1 = "L0", "L1"
KNOWN_LEVELS = (LEVEL_L0, LEVEL_L1, LEVEL_GLOBAL)

# level skip reasons (decided before any CBS call)
SKIP_NOT_IN_LADDER = "NOT_IN_LADDER"
SKIP_NO_GROUP = "NO_GROUP"
SKIP_EQUALS_ALL = "EQUALS_ALL_AGENTS"
SKIP_NO_EXPANSION = "SAME_AS_PREVIOUS_LEVEL"
SKIP_GOAL_BLOCKED = "GOAL_BLOCKED"
SKIP_UNREACHABLE = "GOAL_UNREACHABLE_WITH_OUTSIDE_HELD"
SKIP_ANALYSIS = "ANALYSIS_UNAVAILABLE"
SKIP_GROUP_SIZE_CAP = "GROUP_LARGER_THAN_CAP"      # selective_groups: skipped, never truncated

# attempt-level reasons for a "success" that is not executed (budget)
BUDGET_OVERRUN = "BUDGET_OVERRUN"
BUDGET_UNVERIFIABLE = "BUDGET_UNVERIFIABLE"

PENDING = (
    "PENDING:REAL_SUBSET_CBS",            # real adapter opt-in; DEV E2E only, moving-outside case unverified
    "PENDING:OUTSIDE_WAIT_POLICY_P2_P3",  # holding outside agents is unverified
    "PENDING:BUDGET_NUMBERS_P4",          # total/per-level ms, max_attempts
    "PENDING:EXPANSION_CLOSURE",          # L1 is one level only
    "PENDING:SKIP_TO_GLOBAL_RULE",        # always the next ladder entry
    "PENDING:FULL_CHECK_WINDOW",          # whole padded plan is checked
    "PENDING:T7_OCCUPY_FOLLOW",           # WFG occupy edge with a moving occupant
)

Cell = tuple[int, int]


def _cells(d) -> dict[int, Cell]:
    return {int(a): (int(p[0]), int(p[1])) for a, p in d.items()}


@dataclass(frozen=True)
class SelectiveConfig:
    ladder: tuple[str, ...] = LADDER_UNTIL_OUTSIDE_POLICY_VERIFIED
    budget: Optional[TriggerBudget] = None
    acknowledge_unverified_outside_policy: bool = False
    # DEV opt-in (selective_groups-v0). Defaults keep the v0 behaviour exactly:
    #   UNION              L0 = union of all WFG groups (baseline)
    #   TRIGGER_COMPONENT  L0 = the WFG group(s) holding the Trigger's agents,
    #                      else the highest-priority group
    #   PRIORITY_PACKING   several groups per request, highest priority first,
    #                      each solved alone, kept only if the composed all-agent
    #                      plan still passes; G fallback if none is kept
    group_policy: str = GROUP_UNION
    max_group_size: Optional[int] = None      # a larger group is SKIPPED, never cut
    blocker_expansion: bool = False           # L1 = verified goal/path blockers (iterative)
    blocker_depth: int = 2
    # adaptive packing (DEV opt-in, selective_groups-v1). None / defaults = v0 packing exactly.
    #   pack_max_groups      groups solved per request (v0: budget.max_attempts - 1); one
    #                        attempt is still reserved for the G fallback, time budgets unchanged
    #   pack_order           PRIORITY (v0) | SMALL_FIRST (smaller groups first, then priority)
    #   episode_attempt_cap  total solver attempts of the episode (all levels); when reached no
    #                        further solver call is made and the request SAFE_STOPs
    pack_max_groups: Optional[int] = None
    pack_order: str = "PRIORITY"
    episode_attempt_cap: Optional[int] = None

    @property
    def opt_in(self) -> bool:
        return tuple(self.ladder) != LADDER_UNTIL_OUTSIDE_POLICY_VERIFIED

    def __post_init__(self):
        if self.group_policy not in GROUP_POLICIES:
            raise ValueError(f"group_policy must be one of {GROUP_POLICIES}")
        if self.max_group_size is not None and (isinstance(self.max_group_size, bool)
                                                or not isinstance(self.max_group_size, int)
                                                or self.max_group_size < 2):
            raise ValueError("max_group_size must be None or an int >= 2")
        if not isinstance(self.blocker_expansion, bool):
            raise ValueError("blocker_expansion must be a bool")
        if isinstance(self.blocker_depth, bool) or not isinstance(self.blocker_depth, int) or self.blocker_depth < 1:
            raise ValueError("blocker_depth must be an int >= 1")
        for name in ("pack_max_groups", "episode_attempt_cap"):
            v = getattr(self, name)
            if v is not None and (isinstance(v, bool) or not isinstance(v, int) or v < 1):
                raise ValueError(f"{name} must be None or an int >= 1")
        if self.pack_order not in ("PRIORITY", "SMALL_FIRST"):
            raise ValueError("pack_order must be PRIORITY or SMALL_FIRST")
        if (self.pack_max_groups is not None or self.pack_order != "PRIORITY") and self.group_policy != GROUP_PACKING:
            raise ValueError("pack_max_groups / pack_order need group_policy=PRIORITY_PACKING")
        if self.episode_attempt_cap is not None and LEVEL_L0 not in tuple(self.ladder):
            raise ValueError("episode_attempt_cap needs an L0 ladder")
        if (self.group_policy != GROUP_UNION or self.max_group_size is not None or self.blocker_expansion) \
                and LEVEL_L0 not in tuple(self.ladder):
            raise ValueError("group_policy / max_group_size / blocker_expansion need an L0 ladder")
        lad = tuple(self.ladder)
        if not lad or lad[-1] != LEVEL_GLOBAL or len(set(lad)) != len(lad) \
                or any(lv not in KNOWN_LEVELS for lv in lad) \
                or list(lad) != sorted(lad, key=KNOWN_LEVELS.index):
            raise ValueError("ladder must be an ordered subset of ('L0', 'L1', 'G') ending with 'G'")
        if self.opt_in:
            if not isinstance(self.budget, TriggerBudget):
                raise ValueError("an L0/L1 ladder needs an explicit TriggerBudget (numbers are PENDING)")
            missing = [lv for lv in lad if lv not in self.budget.level_timeout_ms]
            if missing:
                raise ValueError(f"budget has no level_timeout_ms for {missing}")
            if self.acknowledge_unverified_outside_policy is not True:
                raise ValueError("an L0/L1 ladder needs acknowledge_unverified_outside_policy=True "
                                 "(P1-P5 unresolved; outside WAIT policy unverified)")


@dataclass(frozen=True)
class LevelPlan:
    level: str
    group: tuple[int, ...]
    viable: bool
    skip_reason: str = ""
    goal_blocked: tuple[int, ...] = ()
    unreachable: tuple[int, ...] = ()


@dataclass(frozen=True)
class AttemptRecord:
    level: str
    group: tuple[int, ...]
    timeout_ms: float
    status: Optional[str]                  # status the LADDER saw (overrun success -> "timeout")
    latency_ms: Optional[float]
    full_check_ok: Optional[bool]
    full_check_reason: str
    planner_kind: str                      # "MOCK" | "REAL"
    raw_status: Optional[str] = None       # status the planner returned
    budget_overrun_ms: Optional[float] = None
    solver_invoked: Optional[bool] = None  # None = Mock; real: CBS chain entered?


@dataclass
class SelectiveCallRecord:
    call_index: int
    mode: str                              # "DEFAULT_G" | "OPT_IN"
    trigger_t: Optional[int] = None
    s_t_minus_1: Optional[dict] = None
    intended: Optional[dict] = None
    blocked: tuple = ()
    s_t: Optional[dict] = None
    wfg: Optional[WfgResult] = None
    decision: Optional[SelectiveDecision] = None
    analysis_error: Optional[str] = None
    levels: list = field(default_factory=list)
    attempts: list = field(default_factory=list)
    outcome: str = ""                      # EXECUTE:<level> | SAFE_STOP:<reason> | PASS_THROUGH
    returned_status: Optional[str] = None
    executed_group: Optional[tuple] = None
    outside_held: tuple = ()
    goal_status: Optional[dict] = None
    real_subset_cbs_called: bool = False
    real_global_cbs_called: bool = False
    # selective_groups-v0 record (filled only for a non-UNION policy / blocker expansion)
    group_policy: str = GROUP_UNION
    trigger_agents: tuple = ()
    stall: Optional[dict] = None
    group_candidates: list = field(default_factory=list)     # [(group, priority info)] in order
    group_choice: Optional[str] = None                       # TRIGGER | PRIORITY | NONE
    blocker_expansion: Optional[dict] = None
    packing: list = field(default_factory=list)              # per group: outcome
    pending: tuple = PENDING
    rule_version: str = PLANNER_RULE_VERSION


@dataclass(frozen=True)
class SelectiveReplanResult:
    """ReplanResult-shaped answer handed back to the Runner (opt-in mode)."""
    status: str
    paths: Any
    latency_sec: Optional[float]
    error: Any = None
    level: Optional[str] = None
    group: Optional[tuple] = None


class SelectivePlanner:
    """``planner(current_positions, goals, grid)`` for run_global_hybrid_episode."""

    paths_keying = "agent_id"

    def __init__(self, global_planner: Callable, monitor: ShadowMonitor, config: SelectiveConfig,
                 subset_planner: Optional[Callable] = None, *, allow_real_subset_cbs: bool = False):
        if not isinstance(monitor, ShadowMonitor):
            raise ValueError("SelectivePlanner needs the ShadowMonitor injected into the Runner")
        if not isinstance(config, SelectiveConfig):
            raise ValueError("config must be a SelectiveConfig")
        if getattr(global_planner, "paths_keying", "index") != "agent_id":
            raise ValueError("global_planner must be agent_id keyed (like CbsRuntimePlanner)")
        if config.opt_in:
            if subset_planner is None:
                raise ValueError("an L0/L1 ladder needs a subset_planner")
            if not getattr(subset_planner, "test_only", False):
                if allow_real_subset_cbs is not True or type(subset_planner) is not SubsetCbsPlanner:
                    raise ValueError("PENDING:REAL_SUBSET_CBS -- a non-test_only subset planner is accepted only "
                                     "as SubsetCbsPlanner together with allow_real_subset_cbs=True")
            if not getattr(global_planner, "accepts_timeout_ms", False):
                raise ValueError("an L0/L1 ladder needs a global planner that accepts timeout_ms "
                                 "(per-call timeout <= remaining budget)")
            if not getattr(global_planner, "test_only", False) \
                    and type(global_planner) is not BoundedGlobalCbsPlanner:
                raise ValueError("an L0/L1 ladder accepts a real global planner only as BoundedGlobalCbsPlanner "
                                 "(timeout_ms-bounded); claiming accepts_timeout_ms is not enough")
        self.global_planner = global_planner
        self.subset_planner = subset_planner
        self.allow_real_subset_cbs = allow_real_subset_cbs is True
        self.monitor = monitor
        self.config = config
        self.records: list[SelectiveCallRecord] = []
        self._pending: Optional[tuple] = None    # consumed by SelectivePathValidator
        self._skipped: dict[tuple, int] = {}     # selective_groups: group agent set -> times not chosen

    @property
    def test_only(self):
        return bool(getattr(self.global_planner, "test_only", False))

    # -- Runner entry point --------------------------------------------------
    def __call__(self, current_positions, goals, grid):
        self._pending = None
        rec = SelectiveCallRecord(call_index=len(self.records) + 1,
                                  mode="OPT_IN" if self.config.opt_in else "DEFAULT_G")
        self.records.append(rec)
        try:
            self._analyse(rec, current_positions, goals, grid)
        except Exception as exc:  # analysis must never change the Global path
            rec.analysis_error = f"EXCEPTION:{type(exc).__name__}:{exc}"
        if not self.config.opt_in:
            rec.outcome = "PASS_THROUGH"
            try:
                result = self.global_planner(current_positions, goals, grid)
            except BaseException as exc:                                   # recorded, then propagated
                rec.returned_status = f"EXCEPTION:{type(exc).__name__}"
                raise
            rec.returned_status = getattr(result, "status", None)
            self._pending = ("G",)
            return result
        return self._run_ladder(rec, current_positions, goals, grid)

    # -- analysis (S_{t-1}/intended for WFG, S_t for the rest) ---------------
    def _analyse(self, rec, current_positions, goals, grid):
        step = self.monitor.last_step
        if step is None or step.episode != self.monitor.episode:
            rec.analysis_error = "NO_STEP_OBSERVED"
            return
        rec.trigger_t, rec.s_t_minus_1, rec.intended = step.t, step.s_t_minus_1, step.intended
        rec.blocked, rec.s_t = step.blocked, step.s_t
        if step.s_t_minus_1 is None or step.intended is None:
            rec.analysis_error = "INTENT_NOT_OBSERVED"
            return
        if _cells(current_positions) != step.s_t:
            rec.analysis_error = "S_T_MISMATCH"
            return
        grid_arr = np.array(grid, dtype=np.int64, copy=True)
        rec.wfg = build_wfg(step.s_t_minus_1, step.intended, step.blocked, grid_arr)
        rec.decision = decide_selective(sorted(step.s_t), step.s_t, _cells(goals), rec.wfg)
        rec.group_policy = self.config.group_policy
        if self.config.group_policy != GROUP_UNION:
            rec.trigger_agents = self._trigger_agents(step.t)
            rec.stall = self._stall()

    # -- selective_groups helpers (read-only views of the injected Monitor) ---
    def _trigger_agents(self, t) -> tuple:
        """Agents of the partial-Trigger candidate observed at step t (empty for FULL)."""
        inner = getattr(self.monitor, "inner", None)
        dets = getattr(inner, "detectors", None) or {}
        for name in sorted(dets):
            obs = getattr(dets[name], "observations", None) or []
            if obs and obs[-1].t == t and obs[-1].status == "PARTIAL_CANDIDATE":
                return tuple(sorted(int(a) for a in obs[-1].group))
        return ()

    def _stall(self) -> dict:
        try:
            return {int(a): int(s) for a, s in self.monitor.result.current_no_progress_streaks}
        except Exception:
            return {}

    def _ordered_groups(self, rec) -> list:
        groups = [group_key(g) for g in rec.wfg.groups]
        order = priority_order(groups, rec.stall or {}, rec.blocked, self._skipped)
        rec.group_candidates = [(list(g), info) for g, info in order]
        return [g for g, _ in order]

    def _attempts_left(self) -> float:
        """Solver attempts left under config.episode_attempt_cap (inf when not set)."""
        cap = self.config.episode_attempt_cap
        if cap is None:
            return math.inf
        return cap - sum(len(r.attempts) for r in self.records)

    def _note_choice(self, rec, chosen: set):
        for g, _ in rec.group_candidates:
            key = tuple(g)
            if set(g) & chosen:
                self._skipped.pop(key, None)
            else:
                self._skipped[key] = self._skipped.get(key, 0) + 1

    def _select_l0(self, rec) -> tuple:
        """L0 group per config.group_policy (UNION keeps the v0 rule)."""
        if self.config.group_policy == GROUP_UNION:
            return l0_union_group(rec.wfg.groups)
        ordered = self._ordered_groups(rec)
        if not ordered:
            rec.group_choice = "NONE"
            return ()
        comp = trigger_component(ordered, rec.trigger_agents)
        if comp:
            rec.group_choice = "TRIGGER"
            chosen = comp
        else:
            rec.group_choice = "PRIORITY"
            chosen = ordered[0]
        self._note_choice(rec, set(chosen))
        return tuple(sorted(chosen))

    def _level_plans(self, rec, s_t, goals, grid_arr, l0_group=None) -> dict[str, LevelPlan]:
        ids = tuple(sorted(s_t))
        lad = self.config.ladder
        cap = self.config.max_group_size
        plans = {LEVEL_GLOBAL: LevelPlan(LEVEL_GLOBAL, ids, True)}
        if rec.wfg is None:
            for lv in (LEVEL_L0, LEVEL_L1):
                plans[lv] = LevelPlan(lv, (), False, SKIP_ANALYSIS)
            return plans

        def check(level, group, previous=None):
            if level not in lad:
                return LevelPlan(level, group, False, SKIP_NOT_IN_LADDER)
            if not group:
                return LevelPlan(level, group, False, SKIP_NO_GROUP)
            if set(group) == set(ids):
                return LevelPlan(level, group, False, SKIP_EQUALS_ALL)
            if previous is not None and group == previous:
                return LevelPlan(level, group, False, SKIP_NO_EXPANSION)
            if cap is not None and len(group) > cap:
                return LevelPlan(level, group, False, SKIP_GROUP_SIZE_CAP)
            hits, _ = expansion_candidates(group, s_t, goals)
            gb = tuple(sorted({h.group_agent for h in hits if h.kind == "GOAL_BLOCKED"}))
            held = grid_arr.copy()
            for a in ids:
                if a not in group:
                    held[s_t[a]] = 1
            unreach = tuple(a for a in group
                            if held[goals[a]] == 1 or int(bfs_dist(held, goals[a])[s_t[a]]) < 0)
            if gb:
                return LevelPlan(level, group, False, SKIP_GOAL_BLOCKED, gb, unreach)
            if unreach:
                return LevelPlan(level, group, False, SKIP_UNREACHABLE, gb, unreach)
            return LevelPlan(level, group, True, "", gb, unreach)

        l0 = self._select_l0(rec) if l0_group is None else tuple(sorted(l0_group))
        plans[LEVEL_L0] = check(LEVEL_L0, l0)
        if self.config.blocker_expansion and l0:
            exp = expand_with_blockers(grid_arr, l0, s_t, goals, depth=self.config.blocker_depth,
                                       max_size=cap)
            if l0_group is None:
                rec.blocker_expansion = exp
            l1 = exp["group"]
        else:
            _, add = expansion_candidates(l0, s_t, goals) if l0 else ((), ())
            l1 = tuple(sorted(set(l0) | set(add)))
        plans[LEVEL_L1] = check(LEVEL_L1, l1, previous=l0)
        return plans

    # -- opt-in ladder --------------------------------------------------------
    def _run_ladder(self, rec, current_positions, goals, grid):
        s_t = _cells(current_positions)
        gl = _cells(goals)
        ids = tuple(sorted(s_t))
        grid_arr = np.array(grid, dtype=np.int64, copy=True)
        if rec.analysis_error is not None:
            rec.wfg = None
        budget = self.config.budget
        prior_ms = 0.0                       # PRIORITY_PACKING attempts charged before the ladder
        if self.config.group_policy == GROUP_PACKING and rec.wfg is not None:
            out, prior_ms, n_packed = self._run_packing(rec, current_positions, goals, grid, s_t, gl, ids, grid_arr)
            if out is not None:
                return out
            # nothing kept: the safe existing fallback = G only, with what is left of THIS
            # request's budget (time and attempts); unknown latency -> no further call
            plans = {lv: LevelPlan(lv, (), False, SKIP_NOT_IN_LADDER) for lv in (LEVEL_L0, LEVEL_L1)}
            plans[LEVEL_GLOBAL] = LevelPlan(LEVEL_GLOBAL, ids, True)
            rec.levels = [plans[lv] for lv in KNOWN_LEVELS]
            left_ms = float(budget.total_time_ms) - prior_ms
            left_att = (budget.max_attempts - n_packed if self.config.pack_max_groups is None else 1)
            left_att = min(left_att, self._attempts_left())
            if not math.isfinite(prior_ms) or left_ms <= 0 or left_att < 1:
                why = "EPISODE_ATTEMPT_CAP" if self._attempts_left() < 1 else "PACKING_BUDGET_EXHAUSTED"
                rec.outcome = f"SAFE_STOP:{why}"
                rec.returned_status = "timeout"
                lat = prior_ms / 1000.0 if math.isfinite(prior_ms) else None
                return SelectiveReplanResult("timeout", None, lat, f"SELECTIVE_SAFE_STOP:{why}")
            budget = TriggerBudget(total_time_ms=left_ms, max_attempts=left_att,
                                   level_timeout_ms=dict(budget.level_timeout_ms))
            ladder = (LEVEL_GLOBAL,)
        else:
            plans = self._level_plans(rec, s_t, gl, grid_arr)
            rec.levels = [plans[lv] for lv in KNOWN_LEVELS]
            ladder = tuple(lv for lv in self.config.ladder if plans[lv].viable)   # always ends in G
        attempts: list[Attempt] = []
        results = []
        while True:
            step = next_ladder_step(ladder, attempts, budget)
            if step.action == ACTION_CALL and self._attempts_left() < 1:
                # episode solver-attempt cap (opt-in): no further solver call, SAFE_STOP
                latencies = [a.latency_ms for a in attempts]
                tot = None if any(v is None for v in latencies) else (sum(latencies) + prior_ms) / 1000.0
                rec.outcome = "SAFE_STOP:EPISODE_ATTEMPT_CAP"
                rec.returned_status = "timeout"
                return SelectiveReplanResult("timeout", None, tot if math.isfinite(prior_ms) else None,
                                             "SELECTIVE_SAFE_STOP:EPISODE_ATTEMPT_CAP")
            if step.action == ACTION_CALL:
                plan = plans[step.level]
                res, att, extra = self._call_level(rec, plan, current_positions, goals, grid, s_t, gl, ids,
                                                   step.timeout_ms)
                rec.attempts.append(att)
                attempts.append(Attempt(level=plan.level, group=plan.group, status=att.status,
                                        latency_ms=att.latency_ms, full_check_ok=att.full_check_ok))
                results.append((res, extra))
                continue
            latencies = [a.latency_ms for a in attempts]
            total_sec = None if any(v is None for v in latencies) else (sum(latencies) + prior_ms) / 1000.0
            if step.action == ACTION_EXECUTE and (total_sec is None
                                                  or total_sec * 1000.0 > float(self.config.budget.total_time_ms)):
                # second guard: never execute a plan whose Trigger spent more than its budget
                rec.outcome = "SAFE_STOP:TIME_BUDGET_OVERRUN"
                rec.returned_status = "timeout"
                return SelectiveReplanResult("timeout", None, total_sec, "SELECTIVE_SAFE_STOP:TIME_BUDGET_OVERRUN")
            if step.action == ACTION_EXECUTE:
                res, extra = results[-1]
                rec.outcome = f"EXECUTE:{step.level}"
                if step.level == LEVEL_GLOBAL:
                    rec.executed_group = ids
                    self._pending = ("G",)
                    out = SelectiveReplanResult("success", res.paths, total_sec, None, LEVEL_GLOBAL, ids)
                else:
                    composed = extra
                    rec.executed_group = composed.group
                    rec.outside_held = composed.outside
                    rec.goal_status = dict(composed.goal_status)
                    self._pending = ("SELECTIVE", composed.group, composed.full_paths)
                    out = SelectiveReplanResult("success", composed.full_paths, total_sec, None,
                                                step.level, composed.group)
                rec.returned_status = out.status
                return out
            # SAFE_STOP: a non-success status -> the Runner's boundary refuses, no move.
            last = attempts[-1].status if attempts else None
            if step.reason == "FULL_CHECK_FAILED" or last in (None, "success"):
                status = "invalid_path"
            else:
                status = last if last in CBS_STATUSES else str(last)
            rec.outcome = f"SAFE_STOP:{step.reason}"
            rec.returned_status = status
            return SelectiveReplanResult(status, None, total_sec, f"SELECTIVE_SAFE_STOP:{step.reason}")

    def _run_packing(self, rec, current_positions, goals, grid, s_t, gl, ids, grid_arr):
        """PRIORITY_PACKING: (result or None, charged ms, attempts used).

        Groups in order: the Trigger component first (if any), then the rest by
        priority. Each group is solved ALONE (outside held at S_t, unchanged
        subset adapter) and kept only if the composition of all kept groups
        still passes the all-agent check (compose_selective_plan: Path Guard goal
        rule, map / vertex / edge over every agent). One attempt of the request's
        max_attempts is reserved for the G fallback."""
        budget = self.config.budget
        ordered = self._ordered_groups(rec)
        tc = trigger_component(ordered, rec.trigger_agents)
        rest = [g for g in ordered if not (tc and set(g) <= set(tc))]
        if self.config.pack_order == "SMALL_FIRST":
            rank = {g: i for i, g in enumerate(rest)}          # priority order breaks size ties
            rest.sort(key=lambda g: (len(g), rank[g]))
        seq = ([tc] if tc else []) + rest
        rec.group_choice = "PACKING" if seq else "NONE"
        max_group_attempts = (budget.max_attempts - 1 if self.config.pack_max_groups is None
                              else self.config.pack_max_groups)
        level_ms = float(budget.level_timeout_ms[LEVEL_L0])
        used_ms, n, kept, tried = 0.0, 0, {}, set()
        for g in seq:
            entry = {"group": list(g)}
            rec.packing.append(entry)
            if n >= max_group_attempts or self._attempts_left() < 2:   # keep 1 for the G fallback
                entry["outcome"] = "SKIP:ATTEMPT_BUDGET"
                continue
            if set(g) & set(kept):
                entry["outcome"] = "SKIP:OVERLAP_WITH_KEPT"
                continue
            lp = self._level_plans(rec, s_t, gl, grid_arr, l0_group=g)
            plan = lp[LEVEL_L0] if lp[LEVEL_L0].viable else lp[LEVEL_L1] if lp[LEVEL_L1].viable else None
            if plan is None:
                entry["outcome"] = f"SKIP:{lp[LEVEL_L0].skip_reason}|{lp[LEVEL_L1].skip_reason}"
                continue
            if set(plan.group) & set(kept):
                entry["outcome"] = "SKIP:OVERLAP_WITH_KEPT"
                continue
            remaining = float(budget.total_time_ms) - used_ms
            if remaining <= 0:
                entry["outcome"] = "SKIP:TIME_BUDGET"
                break
            res, att, _ = self._call_level(rec, plan, current_positions, goals, grid, s_t, gl, ids,
                                           min(level_ms, remaining))
            rec.attempts.append(att)
            n += 1
            tried |= set(plan.group)
            used_ms += att.latency_ms if att.latency_ms is not None else math.inf
            entry.update(level=plan.level, solved_group=list(plan.group), status=att.status,
                         latency_ms=att.latency_ms)
            if att.status == "success" and att.full_check_ok:
                trial = dict(kept)
                trial.update({a: res.paths[a] for a in plan.group})
                comp = compose_selective_plan(trial, s_t, gl, ids, grid)
                if comp.ok:
                    kept = trial
                    entry["outcome"] = "KEPT"
                else:
                    entry["outcome"] = f"REJECTED_COMPOSE:{comp.reason}"
            else:
                entry["outcome"] = f"FAILED:{att.status}:{att.full_check_reason}"
            if not math.isfinite(used_ms):
                break
        self._note_choice(rec, tried)
        if kept and math.isfinite(used_ms) and used_ms <= float(budget.total_time_ms):
            comp = compose_selective_plan(kept, s_t, gl, ids, grid)
            if comp.ok:
                rec.outcome = "EXECUTE:L0_PACKED"
                rec.executed_group = comp.group
                rec.outside_held = comp.outside
                rec.goal_status = dict(comp.goal_status)
                rec.levels = [LevelPlan(LEVEL_L0, comp.group, True), LevelPlan(LEVEL_L1, (), False, SKIP_NOT_IN_LADDER),
                              LevelPlan(LEVEL_GLOBAL, ids, True)]
                self._pending = ("SELECTIVE", comp.group, comp.full_paths)
                rec.returned_status = "success"
                return (SelectiveReplanResult("success", comp.full_paths, used_ms / 1000.0, None, LEVEL_L0,
                                              comp.group), used_ms, n)
        return None, used_ms, n

    def _call_level(self, rec, plan, current_positions, goals, grid, s_t, gl, ids, timeout_ms):
        planner = self.global_planner if plan.level == LEVEL_GLOBAL else self.subset_planner
        real = not getattr(planner, "test_only", False)
        n0 = len(planner.calls) if real else 0          # real planners are the two adapter classes
        invoked = None
        try:
            if plan.level == LEVEL_GLOBAL:
                res = planner(current_positions, goals, grid, timeout_ms=timeout_ms)
            else:
                res = planner({a: s_t[a] for a in plan.group}, {a: gl[a] for a in plan.group},
                              np.array(grid, copy=True),
                              outside={a: s_t[a] for a in ids if a not in plan.group},
                              timeout_ms=timeout_ms)
        finally:
            if real:                                    # from the planner's own record, also on exception
                invoked = any(c.get("called") is True for c in planner.calls[n0:])
                if invoked and plan.level == LEVEL_GLOBAL:
                    rec.real_global_cbs_called = True
                elif invoked:
                    rec.real_subset_cbs_called = True
        raw_status = getattr(res, "status", None)
        status = raw_status
        lat = getattr(res, "latency_sec", None)
        try:
            lat_ms = None if lat is None or isinstance(lat, bool) else float(lat) * 1000.0
        except (TypeError, ValueError):
            lat_ms = None
        if lat_ms is not None and not (math.isfinite(lat_ms) and lat_ms >= 0.0):
            lat_ms = None                               # NaN / inf / negative = unknown, never "within budget"
        ok, why, extra, overrun = None, "", None, None
        if lat_ms is not None and lat_ms > float(timeout_ms):
            overrun = lat_ms - float(timeout_ms)
        if status == "success" and (lat_ms is None or overrun is not None):
            # a late (or unmeasured) success is a missed deadline: never executed, no paths checked
            status = "timeout"
            why = (f"{BUDGET_UNVERIFIABLE}:latency unknown" if lat_ms is None else
                   f"{BUDGET_OVERRUN}:{lat_ms:.3f}ms>{float(timeout_ms):.3f}ms")
        if status == "success":
            if plan.level == LEVEL_GLOBAL:
                try:
                    ok, why = PathGuardValidator()(grid, s_t, gl, res.paths)
                except Exception as exc:
                    ok, why = False, f"{type(exc).__name__}"
            else:
                raw = getattr(res, "paths", None)
                if not isinstance(raw, dict) or set(raw) != set(plan.group):
                    ok, why = False, "SELECTIVE_GROUP_RESULT:agent_set"
                else:
                    composed = compose_selective_plan(raw, s_t, gl, ids, grid)
                    ok, why, extra = composed.ok, composed.reason, composed
        kind = "REAL" if real else "MOCK"
        return res, AttemptRecord(plan.level, plan.group, float(timeout_ms), status, lat_ms, ok, why, kind,
                                  raw_status, overrun, invoked), extra


class SelectivePathValidator:
    """``path_validator`` paired with one SelectivePlanner.

    G plan          -> the real PathGuardValidator, unchanged (all-agent goal check kept).
    Selective plan  -> SelectiveFullPathValidator(group) AND the paths must be
                       exactly the plan the planner composed and checked.
    Nothing pending -> rejected. Each verdict consumes the pending plan."""

    def __init__(self, planner: SelectivePlanner):
        if not isinstance(planner, SelectivePlanner):
            raise ValueError("SelectivePathValidator needs its SelectivePlanner")
        self.planner = planner
        self.calls: list[tuple] = []

    def __call__(self, grid, starts, goals, paths):
        pending, self.planner._pending = self.planner._pending, None
        if pending is None:
            verdict = (False, "SELECTIVE_NO_PENDING_PLAN")
        elif pending[0] == "G":
            verdict = PathGuardValidator()(grid, starts, goals, paths)
        else:
            _, group, full = pending
            verdict = SelectiveFullPathValidator(group)(grid, starts, goals, paths)
            if verdict[0]:
                given = {int(a): [tuple(c) for c in p] for a, p in paths.items()}
                if given != full:
                    verdict = (False, "SELECTIVE_PLAN_NOT_THE_COMPOSED_ONE")
        self.calls.append(("G" if pending and pending[0] == "G" else
                           "SELECTIVE" if pending else None, verdict))
        return verdict
