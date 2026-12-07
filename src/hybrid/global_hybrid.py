"""Global Hybrid Runner v0: IL -> TRIGGER -> CBS_REQUEST -> CBS_EXEC ->
IL_RESUME / SAFE_STOP (docs/global_hybrid_runner_v0.md).

A separate runner -- scripts/run_il.py, MAPFStepSimulator, DeadlockMonitor
and EpisodeLogger are used as-is and never modified.

Safety invariants enforced here regardless of any injected policy:
  * I-1  one CBS request per Trigger event: only a FRESH Trigger
         (trigger_timestep == this step's t) is acted on, and each
         trigger_timestep at most once. DeadlockMonitor keeps reporting
         TRIGGER_FULL_REPEAT after its first repeat, so a stale code must
         never cause another call.
  * I-2  no CBS request when the Monitor reports an overlap integrity issue.
  * I-3  position overlap after any step ends the episode (INTEGRITY_ABORT,
         failure_reason=integrity_overlap -- same meaning as run_il.py).
  * I-4  a plan refused by the boundary, a failed CBS call, or an
         expected/actual mismatch during CBS_EXEC means no further move
         from that plan; SAFE_STOP issues no further move at all.

Not agreed yet with the CBS side, therefore injected and never defaulted:
H_exec (``GlobalHybridConfig.h_exec``), the IL-resume rule
(``resume_policy``), the CBS recall rule (``recall_policy``) and SAFE_STOP's
record contents (``safe_stop_handler``).

Optional, DEV opt-in only (``GlobalHybridConfig.rearm``, default None -- with
None every line of the original state machine runs exactly as before):
  * on every IL_RESUME -> IL transition the Monitor is rearmed exactly once
    (``monitor.rearm(actual positions, info["t"])``), never during CBS_EXEC,
    so a re-stall after the resume becomes a fresh Trigger;
  * every fresh Trigger is checked, in this order, against the call limit
    (first call included), the cumulative recorded CBS latency, the
    cooldown since the last IL resume and the S_t of every earlier call.
    A failed check ends the episode in SAFE_STOP with that stop_reason
    (RECALL_LIMIT_EXCEEDED / CBS_TIME_BUDGET_EXCEEDED /
    RECALL_COOLDOWN_ACTIVE / RECALL_SAME_STATE) and no further move.
The limit values live in ``MonitorRearmConfig``, which has no defaults.

Optional, DEV opt-in only (keyword ``extra_trigger`` of
``run_global_hybrid_episode``, default None -- with None nothing below runs and
results are unchanged; ``GlobalHybridConfig`` is not changed): a second Trigger
source (the DEV Partial Trigger ``PartialTriggerSource``). It requires
``rearm`` (so the same call limit / budget / cooldown / same-S_t gates apply)
and must be bound to exactly this run's ``planner`` and ``monitor``
(``bound_planner`` / ``bound_monitor`` identity). It is consulted only in IL,
only when the Monitor has NOT reported a fresh full repeat at that step (FULL
has priority), at most once per step, and its event then goes through the
same overlap-integrity check, recall guard and recall policy as a FULL Trigger
(I-1/I-2 unchanged). This module never interprets the event itself.

``planner(current_positions, goals, grid) -> ReplanResult``, keyed by the
planner's ``paths_keying`` attribute:
  * "index" (default, Mock planners): positional lists in
    ``sorted(agent_id)`` order, paths indexed 0..n-1 (replan_with_status()).
  * "agent_id" (src/hybrid/cbs_runtime_bridge.CbsRuntimePlanner):
    {agent_id: pos} dicts in, paths keyed by agent_id out
    (run_cbs_runtime()). The runner does not convert in either direction.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any, Callable, Dict, Optional, Protocol

from src.common import spec
from src.hybrid.replan_boundary import accept_replan_result, check_validator_pairing
from src.simulator.mapf_step_simulator import MAPFStepSimulator

# States
IL = "IL"
TRIGGER = "TRIGGER"
CBS_REQUEST = "CBS_REQUEST"
CBS_EXEC = "CBS_EXEC"
IL_RESUME = "IL_RESUME"
SAFE_STOP = "SAFE_STOP"

# Terminations
SUCCESS = "SUCCESS"
TIMEOUT = "TIMEOUT"
INTEGRITY_ABORT = "INTEGRITY_ABORT"

# SAFE_STOP reasons of the optional rearm / bounded-recall guard
RECALL_LIMIT_EXCEEDED = "RECALL_LIMIT_EXCEEDED"
CBS_TIME_BUDGET_EXCEEDED = "CBS_TIME_BUDGET_EXCEEDED"
RECALL_COOLDOWN_ACTIVE = "RECALL_COOLDOWN_ACTIVE"
RECALL_SAME_STATE = "RECALL_SAME_STATE"


class ResumePolicy(Protocol):
    def after_exec(self, context: Dict[str, Any]) -> str:
        """Return IL or SAFE_STOP once a CBS execution window has ended."""


class RecallPolicy(Protocol):
    def allow_call(self, call_count: int, trigger_timestep: int) -> bool:
        """Whether a fresh Trigger may start a CBS request."""


class SafeStopHandler(Protocol):
    def on_safe_stop(self, reason: str, context: Dict[str, Any]) -> Dict[str, Any]:
        """Return the record stored as result["safe_stop"]."""


def _is_int(value):
    return isinstance(value, int) and not isinstance(value, bool)


@dataclass(frozen=True)
class MonitorRearmConfig:
    """Rearm + bounded CBS recall (DEV opt-in). All fields required -- none
    of these values is agreed.

    max_cbs_calls       CBS calls allowed per episode, the first one included.
    cooldown_steps      a recall needs ``t - last IL resume t >= cooldown_steps``.
    cbs_time_budget_ms  a new call needs the summed recorded ``latency_ms`` of
                        all earlier calls to be below this (a call with no
                        recorded latency makes the sum unknown -> refused).
    """

    max_cbs_calls: int
    cooldown_steps: int
    cbs_time_budget_ms: float

    def __post_init__(self):
        if not _is_int(self.max_cbs_calls) or self.max_cbs_calls < 1:
            raise ValueError("max_cbs_calls must be an int >= 1")
        if not _is_int(self.cooldown_steps) or self.cooldown_steps < 0:
            raise ValueError("cooldown_steps must be an int >= 0")
        if (isinstance(self.cbs_time_budget_ms, bool)
                or not isinstance(self.cbs_time_budget_ms, (int, float))
                or not self.cbs_time_budget_ms > 0):
            raise ValueError("cbs_time_budget_ms must be a number > 0")


@dataclass(frozen=True)
class GlobalHybridConfig:
    """The first four fields are required -- none of these rules is agreed
    yet. ``rearm`` is an optional DEV opt-in; None keeps the original
    single-Trigger behaviour."""

    h_exec: int
    resume_policy: ResumePolicy
    recall_policy: RecallPolicy
    safe_stop_handler: SafeStopHandler
    rearm: Optional[MonitorRearmConfig] = None

    def __post_init__(self):
        if not isinstance(self.h_exec, int) or self.h_exec < 1:
            raise ValueError("h_exec must be an int >= 1")
        if self.rearm is not None and not isinstance(self.rearm, MonitorRearmConfig):
            raise ValueError("rearm must be a MonitorRearmConfig or None")


def run_global_hybrid_episode(
    policy,
    grid,
    starts,
    goals,
    max_steps,
    *,
    planner: Callable,
    path_validator: Callable,
    config: GlobalHybridConfig,
    monitor,
    logger=None,
    simulator_cls=MAPFStepSimulator,
    extra_trigger=None,
    recall_guard=None,
    defer_cooldown=False,
):
    """Run one Global Hybrid episode. starts/goals: {agent_id: (row, col)}.

    Returns run_il.run_episode()'s keys plus integrity_abort(_timestep),
    termination, stop_reason, safe_stop, transitions, cbs_calls,
    action_sources ("IL" / "CBS" per executed step), cbs_exec_trace (one
    {t, k, expected, actual, match, overlap} per CBS step) and exec_mismatch
    (the trace entry that caused EXEC_MISMATCH, else None).
    """
    if monitor is None:
        raise ValueError("Global Hybrid requires a DeadlockMonitor")
    check_validator_pairing(planner, path_validator)
    extra = extra_trigger
    if extra is not None:
        if config.rearm is None:
            raise ValueError("extra_trigger needs the rearm / bounded-recall contract (config.rearm)")
        for attr in ("poll", "reset", "describe"):
            if not callable(getattr(extra, attr, None)):
                raise ValueError(f"extra_trigger must provide {attr}()")
        if not isinstance(getattr(extra, "reason", None), str) or extra.reason == "TRIGGER_FULL_REPEAT":
            raise ValueError("extra_trigger needs its own reason string")
        if getattr(extra, "bound_planner", None) is not planner or getattr(extra, "bound_monitor", None) is not monitor:
            raise ValueError("extra_trigger must be bound to this run's planner and monitor")
        extra.reset()
    guard = recall_guard
    if guard is not None:
        # DEV opt-in (progress-aware recall). It can only ADD refusals after the
        # unchanged MonitorRearmConfig checks; it never allows a call they refuse.
        if config.rearm is None:
            raise ValueError("recall_guard needs the rearm / bounded-recall contract (config.rearm)")
        for attr in ("reset", "evaluate", "commit", "describe"):
            if not callable(getattr(guard, attr, None)):
                raise ValueError(f"recall_guard must provide {attr}()")
        guard.reset(goals, grid)
    if defer_cooldown is not False:
        # DEV opt-in: a Trigger refused ONLY by the cooldown is kept pending and
        # re-checked once (all checks, unchanged) at the first IL step where the
        # cooldown has elapsed, instead of SAFE_STOP. No call inside the cooldown.
        if defer_cooldown is not True:
            raise ValueError("defer_cooldown must be a bool")
        if config.rearm is None:
            raise ValueError("defer_cooldown needs the rearm / bounded-recall contract (config.rearm)")
    deferred = None          # pending Trigger record (defer_cooldown only)

    sim = simulator_cls(cbs_solver_root=None, max_steps=max_steps)
    obs = sim.reset(grid, starts, goals)
    policy.reset(grid, goals)
    monitor.reset(sim._positions, goals)

    trajectory = [{aid: tuple(pos) for aid, pos in sim._positions.items()}]
    actions_log = []
    action_sources = []
    transitions = []
    cbs_calls = []
    cbs_exec_trace = []
    exec_mismatch = None
    handled_triggers = set()
    paths_keying = getattr(planner, "paths_keying", "index")

    info = {"t": 0, "all_at_goal": False, "timed_out": False}
    done = False
    integrity_abort = False
    termination = None
    stop_reason = None
    safe_stop_record = None
    state = IL
    s_t = None
    plan = None
    exec_k = 0
    exec_horizon = 0
    rearm_cfg = config.rearm
    monitor_rearms = []     # rearm mode only: one entry per IL_RESUME -> IL
    triggers = []           # rearm mode only: every fresh Trigger and what happened to it
    last_resume_t = None

    def current_positions():
        return {aid: tuple(sim._positions[aid]) for aid in sim._agent_ids}

    def recall_refusal(t):
        """Rearm mode: the SAFE_STOP reason that forbids a CBS call at t, or None."""
        if len(cbs_calls) >= rearm_cfg.max_cbs_calls:
            return RECALL_LIMIT_EXCEEDED
        latencies = [c["latency_ms"] for c in cbs_calls]
        if any(v is None for v in latencies) or sum(latencies) >= rearm_cfg.cbs_time_budget_ms:
            return CBS_TIME_BUDGET_EXCEEDED
        if last_resume_t is not None and t - last_resume_t < rearm_cfg.cooldown_steps:
            return RECALL_COOLDOWN_ACTIVE
        now = current_positions()
        if any(c["s_t"] == now for c in cbs_calls):
            return RECALL_SAME_STATE
        return None

    def move_to(new_state, reason=""):
        nonlocal state
        transitions.append({"t": info["t"], "from": state, "to": new_state, "reason": reason})
        state = new_state

    def context():
        return {
            "t": info["t"],
            "positions": dict(sim._positions),
            "cbs_call_count": len(cbs_calls),
            "executed_cbs_steps": exec_k,
        }

    def run_step(actions, source):
        """One simulator step + Monitor/logger bookkeeping, as in run_il.py."""
        nonlocal obs, done, info
        before_positions = {aid: sim._positions[aid] for aid in sim._agent_ids}
        obs, done, info = sim.step(actions)
        overlap = len(set(sim._positions.values())) != len(sim._positions)
        actions_log.append(dict(actions))
        action_sources.append(source)
        trajectory.append({aid: tuple(pos) for aid, pos in sim._positions.items()})

        goal_distance_before = {
            aid: int(policy._dist[aid][before_positions[aid][0], before_positions[aid][1]])
            for aid in sim._agent_ids
        }
        goal_distance_after = {
            aid: int(policy._dist[aid][sim._positions[aid][0], sim._positions[aid][1]])
            for aid in sim._agent_ids
        }
        intended_positions = {}
        for aid in sim._agent_ids:
            drow, dcol = spec.ACTION_DELTA[actions[aid]]
            intended_positions[aid] = (before_positions[aid][0] + drow, before_positions[aid][1] + dcol)
        r = monitor.observe_step(
            info["t"], sim._positions, sim._last_conflict_types,
            current_positions=before_positions,
            intended_positions=intended_positions,
            goal_distance_before=goal_distance_before,
            goal_distance_after=goal_distance_after,
        )
        if logger is not None:
            from scripts.run_il import _log_step
            _log_step(
                logger, sim, policy, before_positions, actions, info, done,
                trigger_reason=r.trigger_reason_code,
                integrity_abort=overlap,
            )
        return r, overlap

    def finish_if_done():
        nonlocal termination
        if done:
            termination = SUCCESS if info["all_at_goal"] else TIMEOUT
        return termination is not None

    while termination is None:
        if state == IL:
            r, overlap = run_step(policy.act(obs, sim._positions), IL)
            if overlap:
                integrity_abort = True
                termination = INTEGRITY_ABORT
                break
            if finish_if_done():
                break
            t = info["t"]
            fresh_trigger = (
                r.trigger_reason_code == "TRIGGER_FULL_REPEAT"
                and r.trigger_timestep == t
                and t not in handled_triggers
            )
            trigger_reason = "TRIGGER_FULL_REPEAT"
            extra_event = None
            if extra is not None and not fresh_trigger and t not in handled_triggers:
                # FULL has priority; the extra source is asked at most once per step
                extra_event = extra.poll(t)
                if extra_event is not None:
                    fresh_trigger, trigger_reason = True, extra.reason
            from_deferred = None
            if fresh_trigger:
                deferred = None      # a new Trigger supersedes a pending one
            elif (deferred is not None and t not in handled_triggers
                  and last_resume_t is not None and t - last_resume_t >= rearm_cfg.cooldown_steps):
                from_deferred, deferred = deferred, None
                fresh_trigger = True
                trigger_reason = from_deferred.get("reason", "TRIGGER_FULL_REPEAT")
            if fresh_trigger and rearm_cfg is not None:
                handled_triggers.add(t)
                record = {"t": t, "first_seen": r.first_seen, "period": r.period,
                          "blocking_type": r.blocking_type, "positions": current_positions(),
                          "cbs_calls_before": len(cbs_calls)}
                if extra is not None:
                    record["reason"] = trigger_reason
                    record["extra_event"] = None if extra_event is None else extra.describe(extra_event)
                if from_deferred is not None:
                    record["deferred_from_t"] = from_deferred["t"]
                    record["extra_event"] = from_deferred.get("extra_event")
                triggers.append(record)
                if r.overlap_integrity_status != "CLEAN":
                    record["outcome"] = "OVERLAP_NOT_CLEAN"
                    continue
                refusal = recall_refusal(t)
                if refusal == RECALL_COOLDOWN_ACTIVE and defer_cooldown:
                    record["outcome"] = "DEFERRED_COOLDOWN"
                    deferred = record
                    continue
                guard_eval = None
                if refusal is None and guard is not None:
                    guard_eval = guard.evaluate(t, current_positions(), record, len(cbs_calls))
                    record["recall_guard"] = guard_eval
                    refusal = guard_eval.get("refusal")
                if refusal is not None:
                    record["outcome"] = refusal
                    stop_reason = refusal
                    move_to(SAFE_STOP, refusal)
                    continue
                if config.recall_policy.allow_call(len(cbs_calls), t):
                    record["outcome"] = "CBS_REQUEST"
                    if guard_eval is not None:
                        guard.commit(guard_eval)
                    move_to(TRIGGER, trigger_reason)
                else:
                    record["outcome"] = "RECALL_POLICY_DENIED"
            elif fresh_trigger:
                handled_triggers.add(t)
                if (
                    r.overlap_integrity_status == "CLEAN"
                    and config.recall_policy.allow_call(len(cbs_calls), t)
                ):
                    move_to(TRIGGER, "TRIGGER_FULL_REPEAT")

        elif state == TRIGGER:
            s_t = {aid: tuple(sim._positions[aid]) for aid in sim._agent_ids}
            move_to(CBS_REQUEST)

        elif state == CBS_REQUEST:
            agent_order = tuple(sim._agent_ids)
            call = {
                "trigger_timestep": info["t"],
                "agent_order": agent_order,
                "s_t": dict(s_t),
                "status": None,
                "accepted": False,
                "reason": "",
                "error": None,
                "latency_ms": None,
            }
            cbs_calls.append(call)
            try:
                if paths_keying == "agent_id":
                    result = planner(
                        {aid: s_t[aid] for aid in agent_order},
                        {aid: tuple(goals[aid]) for aid in agent_order},
                        grid,
                    )
                else:
                    result = planner(
                        [s_t[aid] for aid in agent_order],
                        [tuple(goals[aid]) for aid in agent_order],
                        grid,
                    )
            except Exception as exc:
                call["error"] = f"{type(exc).__name__}: {exc}"
                call["reason"] = "PLANNER_EXCEPTION"
                stop_reason = "PLANNER_EXCEPTION"
                move_to(SAFE_STOP, stop_reason)
                continue
            call["status"] = getattr(result, "status", None)
            call["error"] = getattr(result, "error", None)
            latency_sec = getattr(result, "latency_sec", None)
            call["latency_ms"] = None if latency_sec is None else latency_sec * 1000.0

            outcome = accept_replan_result(
                result,
                agent_order=agent_order,
                current_positions=s_t,
                goals=goals,
                grid=grid,
                path_validator=path_validator,
                paths_keying=paths_keying,
            )
            call["accepted"] = outcome.accepted
            call["reason"] = outcome.reason
            if not outcome.accepted:
                stop_reason = outcome.reason
                move_to(SAFE_STOP, stop_reason)
                continue
            plan = outcome.plan
            exec_k = 0
            exec_horizon = min(config.h_exec, len(plan.actions))
            if exec_horizon == 0:
                move_to(IL_RESUME, "EMPTY_PLAN")
            else:
                move_to(CBS_EXEC)

        elif state == CBS_EXEC:
            expected = plan.expected[exec_k]
            r, overlap = run_step(dict(plan.actions[exec_k]), "CBS")
            exec_k += 1
            actual = {aid: tuple(sim._positions[aid]) for aid in sim._agent_ids}
            entry = {
                "t": info["t"], "k": exec_k,
                "expected": dict(expected), "actual": actual,
                "match": actual == expected, "overlap": overlap,
            }
            cbs_exec_trace.append(entry)
            if overlap:
                integrity_abort = True
                termination = INTEGRITY_ABORT
                break
            if actual != expected:
                exec_mismatch = entry
                stop_reason = "EXEC_MISMATCH"
                move_to(SAFE_STOP, stop_reason)
                continue
            if finish_if_done():
                break
            if exec_k >= exec_horizon:
                move_to(IL_RESUME, "EXEC_WINDOW_END")

        elif state == IL_RESUME:
            decision = config.resume_policy.after_exec(context())
            if decision == IL:
                plan = None
                if rearm_cfg is not None:
                    # Exactly once per IL_RESUME -> IL, after the last observed
                    # step (the final CBS step, or the Trigger step for
                    # EMPTY_PLAN), with the simulator's actual positions.
                    positions = current_positions()
                    monitor.rearm(positions, info["t"])
                    last_resume_t = info["t"]
                    monitor_rearms.append({"t": info["t"], "positions": positions,
                                           "after_call": len(cbs_calls),
                                           "resume_reason": transitions[-1]["reason"]})
                move_to(IL)
            elif decision == SAFE_STOP:
                stop_reason = "RESUME_POLICY_SAFE_STOP"
                move_to(SAFE_STOP, stop_reason)
            else:
                raise ValueError(f"resume_policy returned unknown state {decision!r}")

        elif state == SAFE_STOP:
            plan = None
            safe_stop_record = config.safe_stop_handler.on_safe_stop(stop_reason, context())
            termination = SAFE_STOP

    final = {aid: tuple(pos) for aid, pos in sim._positions.items()}
    result = {
        "steps": info["t"],
        "done": bool(done),
        "all_at_goal": bool(info["all_at_goal"]),
        "timed_out": bool(info["timed_out"]),
        "final_positions": final,
        "goals": {aid: tuple(g) for aid, g in goals.items()},
        "trajectory": trajectory,
        "actions": actions_log,
        "integrity_abort": integrity_abort,
        "integrity_abort_timestep": info["t"] if integrity_abort else None,
        "termination": termination,
        "stop_reason": stop_reason,
        "safe_stop": safe_stop_record,
        "transitions": transitions,
        "cbs_calls": cbs_calls,
        "action_sources": action_sources,
        "cbs_exec_trace": cbs_exec_trace,
        "exec_mismatch": exec_mismatch,
    }
    if rearm_cfg is not None:  # extra keys in rearm mode only
        result["rearm_config"] = asdict(rearm_cfg)
        result["monitor_rearms"] = monitor_rearms
        result["triggers"] = triggers
        result["monitor_trigger_history"] = [asdict(h) for h in monitor.trigger_history]
    if guard is not None:
        result["recall_guard"] = guard.describe()
    if defer_cooldown:
        result["defer_cooldown"] = True
    return result
