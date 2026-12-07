"""Progress-aware recall guard (DEV opt-in, progress-recall-v0) + its Runner hook.

Unit tests drive the guard directly; Runner tests reuse the Mock setup of
tests/test_global_hybrid_rearm.py (3x4 open grid, all-WAIT IL, Mock CBS).
Limit values here are test-only, not agreed policy.
"""

import unittest

import numpy as np

from scripts.run_hybrid_resume_dev import DEV_REARM_MAX_CBS_CALLS, dev_rearm_config
from src.compare.common_runner import (
    GLOBAL_HYBRID_DEV_H3_REARM,
    IL_ONLY,
    PURE_CBS_DEV_SINGLE_PLAN,
    RunSpec,
    _check_spec,
)
from src.hybrid.global_hybrid import RECALL_LIMIT_EXCEEDED
from src.hybrid.progress_recall import (
    RECALL_NO_PROGRESS_LIMIT,
    RECALL_SAME_EVENT_LIMIT,
    ProgressAwareRecallGuard,
    ProgressRecallConfig,
)
from tests.hybrid_mocks import success
from tests.test_global_hybrid_rearm import (
    BASE_RESULT_KEYS,
    P1,
    REARM_KEYS,
    SequencePlanner,
    _route,
    _run,
    rearm_cfg,
)

GRID = np.zeros((3, 4), dtype=np.int64)
GOALS = {0: (0, 3), 1: (2, 3)}
FULL = {"reason": "TRIGGER_FULL_REPEAT"}


def partial(*agents):
    return {"reason": "TRIGGER_PARTIAL_CANDIDATE", "extra_event": {"group": list(agents)}}


def guard(no_progress=2, per_event=2):
    g = ProgressAwareRecallGuard(ProgressRecallConfig(no_progress, per_event))
    g.reset(GOALS, GRID)
    return g


def call(g, t, pos, record=FULL, n=None):
    ev = g.evaluate(t, pos, record, len(g.committed) if n is None else n)
    if ev["refusal"] is None:
        g.commit(ev)
    return ev


class TestConfig(unittest.TestCase):

    def test_no_defaults_and_positive_ints(self):
        with self.assertRaises(TypeError):
            ProgressRecallConfig()                          # pylint: disable=no-value-for-parameter
        for bad in (0, -1, 1.0, True, None):
            with self.assertRaises(ValueError):
                ProgressRecallConfig(bad, 2)
            with self.assertRaises(ValueError):
                ProgressRecallConfig(2, bad)

    def test_guard_needs_config_object(self):
        with self.assertRaises(ValueError):
            ProgressAwareRecallGuard({"max_no_progress_calls": 2, "max_calls_per_event": 2})


class TestGuardRules(unittest.TestCase):

    def test_potential_is_true_bfs_distance_sum(self):
        g = guard()
        self.assertEqual(g.potential({0: (0, 0), 1: (2, 0)}), 6)
        self.assertEqual(g.potential({0: (0, 3), 1: (2, 3)}), 0)

    def test_first_call_counts_as_no_progress(self):
        g = guard()
        ev = call(g, 1, {0: (0, 0), 1: (2, 0)})
        self.assertTrue(ev["first_call"])
        self.assertFalse(ev["progress"])
        self.assertEqual(ev["no_progress_streak_after"], 1)

    def test_without_progress_at_most_max_no_progress_calls(self):
        # never any progress -> the old fixed-2 behaviour
        g = guard(no_progress=2, per_event=99)
        s = {0: (0, 0), 1: (2, 0)}
        self.assertIsNone(call(g, 1, s)["refusal"])
        self.assertIsNone(call(g, 4, {0: (1, 0), 1: (2, 0)})["refusal"])   # pot 7 > best 6
        self.assertEqual(call(g, 7, s)["refusal"], RECALL_NO_PROGRESS_LIMIT)

    def test_progress_resets_streak(self):
        g = guard(no_progress=2, per_event=99)
        call(g, 1, {0: (0, 0), 1: (2, 0)})                 # pot 6, streak 1
        ev = call(g, 3, {0: (0, 1), 1: (2, 1)})            # pot 4 < 6
        self.assertTrue(ev["progress"])
        self.assertEqual(ev["no_progress_streak_after"], 0)
        self.assertIsNone(call(g, 5, {0: (1, 1), 1: (2, 1)})["refusal"])   # pot 5: no progress, streak 1
        self.assertIsNone(call(g, 7, {0: (1, 0), 1: (2, 1)})["refusal"])   # pot 6: streak 2
        self.assertEqual(call(g, 9, {0: (1, 1), 1: (2, 1)})["refusal"], RECALL_NO_PROGRESS_LIMIT)

    def test_oscillation_never_refreshes(self):
        # A <-> B back and forth: only the first strict improvement over the
        # best-so-far counts; returning to an already-seen level does not.
        g = guard(no_progress=2, per_event=99)
        a, b = {0: (0, 0), 1: (2, 0)}, {0: (0, 1), 1: (2, 0)}
        seq = [a, b, a, b, a, b]
        refusals = []
        for i, s in enumerate(seq):
            ev = call(g, 2 * i + 1, s)
            refusals.append(ev["refusal"])
            if ev["refusal"]:
                break
        # a(first, streak1) b(progress, streak0) a(streak1) b(pot==best, streak2) a -> refused
        self.assertEqual(refusals, [None, None, None, None, RECALL_NO_PROGRESS_LIMIT])

    def test_leaving_goal_is_not_progress_even_if_goal_count_rises(self):
        g = guard(no_progress=5, per_event=99)
        call(g, 1, {0: (0, 2), 1: (2, 3)})                 # pot 1, agent 1 at goal
        # agent 0 reaches its goal, agent 1 is pushed off two cells: count 1 -> 1, pot 2
        ev = call(g, 3, {0: (0, 3), 1: (1, 2)})
        self.assertEqual(ev["new_at_goal"], [0])
        self.assertEqual(ev["lost_goal"], [1])
        self.assertFalse(ev["progress"])

    def test_same_event_limit_and_new_event(self):
        g = guard(no_progress=99, per_event=2)
        self.assertIsNone(call(g, 1, {0: (0, 0), 1: (2, 0)}, partial(0, 1))["refusal"])
        self.assertIsNone(call(g, 3, {0: (0, 1), 1: (2, 0)}, partial(1, 0))["refusal"])
        self.assertIsNone(call(g, 5, {0: (0, 2), 1: (2, 0)}, partial(1))["refusal"])     # new event
        ev = call(g, 7, {0: (0, 2), 1: (2, 1)}, partial(0, 1))
        self.assertEqual(ev["refusal"], RECALL_SAME_EVENT_LIMIT)
        self.assertEqual(ev["event_calls_before"], 2)

    def test_full_repeat_event_key_is_unfinished_agents(self):
        self.assertEqual(ProgressAwareRecallGuard.event_key(FULL, [1, 0]), ("TRIGGER_FULL_REPEAT", (0, 1)))
        g = guard(no_progress=99, per_event=1)
        self.assertIsNone(call(g, 1, {0: (0, 0), 1: (2, 0)})["refusal"])            # unfinished {0,1}
        self.assertIsNone(call(g, 3, {0: (0, 3), 1: (2, 1)})["refusal"])            # unfinished {1}: new
        self.assertEqual(call(g, 5, {0: (0, 3), 1: (2, 2)})["refusal"], RECALL_SAME_EVENT_LIMIT)

    def test_refused_evaluation_cannot_be_committed(self):
        g = guard(no_progress=1)
        call(g, 1, {0: (0, 0), 1: (2, 0)})
        ev = g.evaluate(3, {0: (1, 0), 1: (2, 0)}, FULL, 1)
        self.assertEqual(ev["refusal"], RECALL_NO_PROGRESS_LIMIT)
        with self.assertRaises(ValueError):
            g.commit(ev)

    def test_evaluate_alone_changes_no_budget_state(self):
        g = guard()
        g.evaluate(1, {0: (0, 0), 1: (2, 0)}, FULL, 0)
        self.assertIsNone(g.best_potential)
        self.assertEqual(g.no_progress_streak, 0)
        self.assertEqual(g.event_counts, {})

    def test_unreachable_cell_is_an_error_not_progress(self):
        grid = GRID.copy()
        grid[0, 1] = grid[1, 1] = grid[2, 1] = 1
        g = ProgressAwareRecallGuard(ProgressRecallConfig(2, 2))
        g.reset(GOALS, grid)
        with self.assertRaises(ValueError):
            g.potential({0: (0, 0), 1: (2, 3)})


class TestRunnerHook(unittest.TestCase):

    def _guarded(self, planner, *, max_calls, no_progress=2, per_event=99, **kw):
        g = ProgressAwareRecallGuard(ProgressRecallConfig(no_progress, per_event))
        from src.hybrid.global_hybrid import GlobalHybridConfig, run_global_hybrid_episode
        from src.common.deadlock_monitor import DeadlockMonitor
        from src.simulator.mapf_step_simulator import MAPFStepSimulator
        from tests.hybrid_mocks import (AcceptAllValidator, AllowAllRecalls, AlwaysResumeIL,
                                        RecordSafeStop, ScriptedPolicy, open_grid)
        config = GlobalHybridConfig(h_exec=1, resume_policy=AlwaysResumeIL(),
                                    recall_policy=AllowAllRecalls(), safe_stop_handler=RecordSafeStop(),
                                    rearm=rearm_cfg(max_calls=max_calls))
        result = run_global_hybrid_episode(
            ScriptedPolicy(), open_grid(), {0: (0, 0), 1: (2, 0)}, GOALS, kw.get("max_steps", 12),
            planner=planner, path_validator=AcceptAllValidator(), config=config,
            monitor=DeadlockMonitor(), simulator_cls=MAPFStepSimulator, recall_guard=g)
        return result, g

    def test_progress_allows_third_call_that_fixed_two_refuses(self):
        p2 = [[(0, 1), (0, 2), (0, 3)], [(2, 1), (2, 2), (2, 3)]]
        p3 = [[(0, 2), (0, 3)], [(2, 2), (2, 3)]]
        # fixed limit 2 (existing behaviour): refused at t=5
        fixed, _ = _run(SequencePlanner(success(P1), success(p2), success(P1)), rearm=rearm_cfg(max_calls=2))
        self.assertEqual(fixed["stop_reason"], RECALL_LIMIT_EXCEEDED)
        # guard on top of absolute limit 6: progress at t=3 and t=5 -> third call allowed
        res, g = self._guarded(SequencePlanner(success(P1), success(p2), success(p3), success(p3)), max_calls=6)
        self.assertEqual([c["trigger_timestep"] for c in res["cbs_calls"]][:3], [1, 3, 5])
        evs = res["recall_guard"]["evaluations"]
        self.assertEqual([e["progress"] for e in evs[:3]], [False, True, True])
        self.assertEqual(set(res) - BASE_RESULT_KEYS - REARM_KEYS, {"recall_guard"})

    def test_guard_refusal_is_safe_stop_without_move(self):
        p2 = [[(0, 1), (0, 2), (0, 3)], [(2, 1), (2, 2), (2, 3)]]
        planner = SequencePlanner(success(P1), success(p2))
        res, _ = self._guarded(planner, max_calls=6, per_event=1)    # FULL triggers share one event key
        self.assertEqual(res["termination"], "SAFE_STOP")
        self.assertEqual(res["stop_reason"], RECALL_SAME_EVENT_LIMIT)
        self.assertEqual(len(planner.calls), 1)
        self.assertEqual(res["steps"], 3)
        self.assertEqual(len(res["action_sources"]), 3)
        self.assertEqual(_route(res)[-1], ("IL", "SAFE_STOP", RECALL_SAME_EVENT_LIMIT))
        self.assertEqual(res["triggers"][-1]["outcome"], RECALL_SAME_EVENT_LIMIT)

    def test_absolute_limit_still_applies_before_guard(self):
        p2 = [[(0, 1), (0, 2), (0, 3)], [(2, 1), (2, 2), (2, 3)]]
        res, g = self._guarded(SequencePlanner(success(P1), success(p2), success(P1)), max_calls=2)
        self.assertEqual(res["stop_reason"], RECALL_LIMIT_EXCEEDED)
        self.assertEqual(len(g.evaluations), 2)                     # not consulted for the refused one

    def test_guard_requires_rearm(self):
        from src.hybrid.global_hybrid import GlobalHybridConfig, run_global_hybrid_episode
        from src.common.deadlock_monitor import DeadlockMonitor
        from tests.hybrid_mocks import (AcceptAllValidator, AllowAllRecalls, AlwaysResumeIL,
                                        RecordSafeStop, ScriptedPolicy, open_grid)
        config = GlobalHybridConfig(h_exec=1, resume_policy=AlwaysResumeIL(),
                                    recall_policy=AllowAllRecalls(), safe_stop_handler=RecordSafeStop())
        with self.assertRaises(ValueError):
            run_global_hybrid_episode(ScriptedPolicy(), open_grid(), {0: (0, 0), 1: (2, 0)}, GOALS, 5,
                                      planner=SequencePlanner(), path_validator=AcceptAllValidator(),
                                      config=config, monitor=DeadlockMonitor(),
                                      recall_guard=ProgressAwareRecallGuard(ProgressRecallConfig(2, 2)))


class TestCooldownDeferral(unittest.TestCase):
    """Mock setup of test_global_hybrid_rearm.test_cooldown_active: resume t=2,
    re-stall t=3 (3 - 2 = 1 < cooldown 2) -> SAFE_STOP by default."""

    P2 = [[(0, 1), (0, 2), (0, 3)], [(2, 1), (2, 2), (2, 3)]]

    def _run(self, planner, defer, **kw):
        from src.hybrid.global_hybrid import GlobalHybridConfig, run_global_hybrid_episode
        from src.common.deadlock_monitor import DeadlockMonitor
        from tests.hybrid_mocks import (AcceptAllValidator, AllowAllRecalls, AlwaysResumeIL,
                                        RecordSafeStop, ScriptedPolicy, open_grid)
        config = GlobalHybridConfig(h_exec=1, resume_policy=AlwaysResumeIL(), recall_policy=AllowAllRecalls(),
                                    safe_stop_handler=RecordSafeStop(),
                                    rearm=rearm_cfg(max_calls=kw.get("max_calls", 6), cooldown=2))
        return run_global_hybrid_episode(
            ScriptedPolicy(), open_grid(), {0: (0, 0), 1: (2, 0)}, GOALS, kw.get("max_steps", 12),
            planner=planner, path_validator=AcceptAllValidator(), config=config,
            monitor=DeadlockMonitor(), defer_cooldown=defer)

    def test_default_is_unchanged_safe_stop(self):
        res = self._run(SequencePlanner(success(P1), success(self.P2)), False)
        self.assertEqual(res["stop_reason"], "RECALL_COOLDOWN_ACTIVE")
        self.assertNotIn("defer_cooldown", res)

    def test_deferred_trigger_is_rechecked_once_after_cooldown(self):
        planner = SequencePlanner(success(P1), success(self.P2), success(self.P2))
        res = self._run(planner, True)
        trig = res["triggers"]
        self.assertEqual(trig[1]["t"], 3)
        self.assertEqual(trig[1]["outcome"], "DEFERRED_COOLDOWN")
        self.assertEqual(trig[2]["t"], 4)                     # resume 2 + cooldown 2
        self.assertEqual(trig[2]["deferred_from_t"], 3)
        self.assertEqual(trig[2]["outcome"], "CBS_REQUEST")
        calls = [c["trigger_timestep"] for c in res["cbs_calls"]]
        self.assertEqual(calls[:2], [1, 4])
        for i, c in enumerate(calls[1:], 1):                  # never inside a cooldown
            self.assertGreaterEqual(c - res["monitor_rearms"][i - 1]["t"], 2)
        self.assertTrue(res["defer_cooldown"])

    def test_other_refusals_still_safe_stop_after_deferral(self):
        # absolute limit 1: the deferred re-check is refused by the call limit
        res = self._run(SequencePlanner(success(P1), success(self.P2)), True, max_calls=1)
        self.assertEqual(res["termination"], "SAFE_STOP")
        self.assertEqual(res["stop_reason"], RECALL_LIMIT_EXCEEDED)

    def test_defer_needs_bool_and_rearm(self):
        from src.hybrid.global_hybrid import GlobalHybridConfig, run_global_hybrid_episode
        from src.common.deadlock_monitor import DeadlockMonitor
        from tests.hybrid_mocks import (AcceptAllValidator, AllowAllRecalls, AlwaysResumeIL,
                                        RecordSafeStop, ScriptedPolicy, open_grid)
        with self.assertRaises(ValueError):
            self._run(SequencePlanner(), "yes")
        config = GlobalHybridConfig(h_exec=1, resume_policy=AlwaysResumeIL(),
                                    recall_policy=AllowAllRecalls(), safe_stop_handler=RecordSafeStop())
        with self.assertRaises(ValueError):
            run_global_hybrid_episode(ScriptedPolicy(), open_grid(), {0: (0, 0), 1: (2, 0)}, GOALS, 5,
                                      planner=SequencePlanner(), path_validator=AcceptAllValidator(),
                                      config=config, monitor=DeadlockMonitor(), defer_cooldown=True)


class TestCommonRunnerVariants(unittest.TestCase):

    def test_shared_default_unchanged(self):
        self.assertEqual(DEV_REARM_MAX_CBS_CALLS, 2)
        self.assertEqual(dev_rearm_config(3).rearm.max_cbs_calls, 2)
        self.assertEqual(dev_rearm_config(3, max_cbs_calls=4).rearm.max_cbs_calls, 4)
        self.assertEqual(dev_rearm_config(3).rearm.max_cbs_calls, 2)   # override did not leak

    def test_variant_only_for_recall_methods(self):
        for m in (IL_ONLY, PURE_CBS_DEV_SINGLE_PLAN):
            with self.assertRaises(ValueError):
                _check_spec(RunSpec(m, "x.json", "out", solver_root="s", rearm_overrides={"max_cbs_calls": 3}))
        with self.assertRaises(ValueError):
            _check_spec(RunSpec(GLOBAL_HYBRID_DEV_H3_REARM, "x.json", "out", solver_root="s",
                                rearm_overrides={"h_exec": 5}))
        _check_spec(RunSpec(GLOBAL_HYBRID_DEV_H3_REARM, "x.json", "out", solver_root="s",
                            rearm_overrides={"max_cbs_calls": 3}))


if __name__ == "__main__":
    unittest.main()
