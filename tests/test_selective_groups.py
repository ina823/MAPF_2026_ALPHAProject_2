"""selective_groups-v0: component-based group selection, priority packing and
verified blocker expansion (Mock CBS only; real-CBS E2E is a separate DEV run).

Fixture: 5x7 open grid, two independent swap pairs far apart and one parked
outside agent.  Group A = {0,1} on rows 0/1, group B = {2,3} on rows 3/4,
agent 4 parked at its goal (2,3).
"""

import unittest

import numpy as np

from scripts.run_selective_mock_dev import TEST_BUDGET, ScriptedGlobalPlanner, success
from src.common.deadlock_monitor import DeadlockMonitor
from src.hybrid.selective_compose import compose_selective_plan
from src.hybrid.selective_groups import (
    direct_blockers,
    expand_with_blockers,
    priority_order,
    trigger_component,
    unreachable_with_outside_held,
)
from src.hybrid.selective_planner import (
    SKIP_GROUP_SIZE_CAP,
    SelectiveCallRecord,
    SelectiveConfig,
    SelectivePathValidator,
    SelectivePlanner,
)
from src.hybrid.selective_shadow import ShadowMonitor
from src.hybrid.wfg import WfgResult
from tests.hybrid_mocks import MockReplanResult

GRID = np.zeros((5, 7), dtype=np.int64)
S_T = {0: (0, 0), 1: (0, 2), 2: (4, 4), 3: (4, 6), 4: (2, 3)}
GOALS = {0: (0, 2), 1: (0, 0), 2: (4, 6), 3: (4, 4), 4: (2, 3)}
PATHS_A = {0: [(0, 0), (1, 0), (1, 1), (1, 2), (0, 2)], 1: [(0, 2), (0, 1), (0, 0)]}
PATHS_B = {2: [(4, 4), (3, 4), (3, 5), (3, 6), (4, 6)], 3: [(4, 6), (4, 5), (4, 4)]}
WFG = WfgResult(edges=(), groups=((0, 1), (2, 3)))


class GroupKeyedSubset:
    """TEST ONLY: answers per requested group (frozenset of agent ids)."""
    test_only = True

    def __init__(self, answers):
        self.answers = answers
        self.calls = []

    def __call__(self, current_positions, goals, grid, *, outside, timeout_ms):
        key = frozenset(current_positions)
        self.calls.append({"group": tuple(sorted(key)), "outside": dict(outside), "timeout_ms": timeout_ms})
        return self.answers.get(key, MockReplanResult(status="no_solution", paths=None, latency_sec=0.01))


def planner(policy, answers, *, cap=None, blockers=False, global_result=None):
    cfg = SelectiveConfig(ladder=("L0", "L1", "G"), budget=TEST_BUDGET, acknowledge_unverified_outside_policy=True,
                          group_policy=policy, max_group_size=cap, blocker_expansion=blockers)
    g = ScriptedGlobalPlanner(global_result) if global_result is not None else ScriptedGlobalPlanner()
    return SelectivePlanner(g, ShadowMonitor(DeadlockMonitor()), cfg, subset_planner=GroupKeyedSubset(answers)), g


def record(trigger=(), stall=None, wfg=WFG, blocked=(0, 1, 2, 3)):
    rec = SelectiveCallRecord(call_index=1, mode="OPT_IN")
    rec.wfg, rec.blocked, rec.trigger_agents = wfg, blocked, tuple(trigger)
    rec.stall = stall or {}
    rec.group_policy = "x"
    return rec


A_OK = success({a: PATHS_A[a] for a in (0, 1)}, 0.05)
B_OK = success({a: PATHS_B[a] for a in (2, 3)}, 0.05)


class TestPureFunctions(unittest.TestCase):

    def test_trigger_component_is_union_of_groups_holding_trigger_agents(self):
        groups = [(0, 1), (2, 3), (5, 6)]
        self.assertEqual(trigger_component(groups, (3,)), (2, 3))
        self.assertEqual(trigger_component(groups, (1, 5)), (0, 1, 5, 6))
        self.assertEqual(trigger_component(groups, ()), ())
        self.assertEqual(trigger_component(groups, (9,)), ())

    def test_priority_is_deterministic_and_starvation_aware(self):
        groups = [(2, 3), (0, 1)]
        order = [g for g, _ in priority_order(groups, {}, (0, 1, 2, 3), {})]
        self.assertEqual(order, [(0, 1), (2, 3)])                       # tie -> smallest id
        order = [g for g, _ in priority_order(groups, {2: 4}, (0, 1, 2, 3), {})]
        self.assertEqual(order[0], (2, 3))                              # longest stall first
        order = [g for g, _ in priority_order(groups, {0: 1}, (0, 1, 2, 3), {(2, 3): 2})]
        self.assertEqual(order[0], (2, 3))                              # skipped twice beats stall 1

    def test_blockers_only_on_verified_paths(self):
        grid = np.zeros((3, 7), dtype=np.int64)
        grid[0, 3] = grid[2, 3] = 1                                     # single passage (1,3)
        s_t = {10: (1, 1), 30: (1, 3), 40: (0, 6)}
        goals = {10: (1, 5), 30: (1, 3), 40: (0, 6)}
        self.assertEqual(unreachable_with_outside_held(grid, (10,), s_t, goals), (10,))
        bl = direct_blockers(grid, (10,), s_t, goals)
        self.assertEqual(sorted(bl), [30])                              # 40 is near but on no path
        exp = expand_with_blockers(grid, (10,), s_t, goals, depth=2, max_size=None)
        self.assertTrue(exp["ok"])
        self.assertEqual(exp["group"], (10, 30))
        refused = expand_with_blockers(grid, (10,), s_t, goals, depth=2, max_size=1)
        self.assertFalse(refused["ok"])
        self.assertEqual(refused["rounds"][0]["refused"], "MAX_GROUP_SIZE")


class TestSelectionPolicies(unittest.TestCase):

    def test_union_default_unchanged(self):
        self.assertEqual(SelectiveConfig().group_policy, "UNION")
        p, _ = planner("UNION", {})
        self.assertEqual(p._select_l0(record()), (0, 1, 2, 3))

    def test_trigger_component_executes_only_that_group(self):
        p, g = planner("TRIGGER_COMPONENT", {frozenset({2, 3}): B_OK})
        rec = record(trigger=(3,))
        res = p._run_ladder(rec, S_T, GOALS, GRID)
        self.assertEqual(res.status, "success")
        self.assertEqual(rec.outcome, "EXECUTE:L0")
        self.assertEqual(rec.executed_group, (2, 3))
        self.assertEqual([c["group"] for c in p.subset_planner.calls], [(2, 3)])
        self.assertEqual(set(p.subset_planner.calls[0]["outside"]), {0, 1, 4})
        self.assertEqual(rec.group_choice, "TRIGGER")
        self.assertEqual(g.calls, [])
        for a in (0, 1, 4):                                              # outside held at S_t
            self.assertTrue(all(c == S_T[a] for c in res.paths[a]))
        self.assertTrue(SelectivePathValidator(p)(GRID, S_T, GOALS, res.paths)[0])

    def test_full_repeat_uses_priority(self):
        p, _ = planner("TRIGGER_COMPONENT", {})
        rec = record(trigger=(), stall={2: 5, 3: 5, 0: 1})
        self.assertEqual(p._select_l0(rec), (2, 3))
        self.assertEqual(rec.group_choice, "PRIORITY")

    def test_no_starvation_over_requests(self):
        p, _ = planner("TRIGGER_COMPONENT", {})
        first = p._select_l0(record())
        second = p._select_l0(record())
        self.assertEqual((first, second), ((0, 1), (2, 3)))

    def test_group_cap_skips_and_never_cuts(self):
        wfg3 = WfgResult(edges=(), groups=((0, 1, 4),))
        p, g = planner("TRIGGER_COMPONENT", {}, cap=2, global_result=success({}, 0.1))
        rec = record(trigger=(0,), wfg=wfg3, blocked=(0,))
        plans = p._level_plans(rec, S_T, GOALS, GRID)
        self.assertEqual(plans["L0"].group, (0, 1, 4))                  # whole group kept
        self.assertFalse(plans["L0"].viable)
        self.assertEqual(plans["L0"].skip_reason, SKIP_GROUP_SIZE_CAP)

    def test_config_validation(self):
        for kw in ({"group_policy": "BOGUS"}, {"max_group_size": 1}, {"max_group_size": True},
                   {"blocker_depth": 0}, {"blocker_expansion": 1}):
            with self.assertRaises(ValueError):
                SelectiveConfig(ladder=("L0", "L1", "G"), budget=TEST_BUDGET,
                                acknowledge_unverified_outside_policy=True, **kw)
        with self.assertRaises(ValueError):
            SelectiveConfig(group_policy="TRIGGER_COMPONENT")            # needs an L0 ladder


class TestPriorityPacking(unittest.TestCase):

    def test_two_independent_groups_in_one_request(self):
        p, g = planner("PRIORITY_PACKING", {frozenset({0, 1}): A_OK, frozenset({2, 3}): B_OK})
        rec = record(trigger=(2,))
        res = p._run_ladder(rec, S_T, GOALS, GRID)
        self.assertEqual(rec.outcome, "EXECUTE:L0_PACKED")
        self.assertEqual(rec.executed_group, (0, 1, 2, 3))
        self.assertEqual([c["group"] for c in p.subset_planner.calls], [(2, 3), (0, 1)])   # trigger first
        self.assertEqual([e["outcome"] for e in rec.packing], ["KEPT", "KEPT"])
        self.assertAlmostEqual(res.latency_sec, 0.1)
        full = compose_selective_plan({**PATHS_A, **PATHS_B}, S_T, GOALS, sorted(S_T), GRID)
        self.assertTrue(full.ok)
        self.assertEqual(res.paths, full.full_paths)
        self.assertTrue(SelectivePathValidator(p)(GRID, S_T, GOALS, res.paths)[0])
        self.assertEqual(g.calls, [])

    def test_cross_group_conflict_is_rejected_not_executed(self):
        # agent 2 waits at (1,1) from t=1; agent 0 (group A) passes (1,1) at t=2 -> vertex conflict
        s_t = {**S_T, 2: (2, 1)}
        goals = {**GOALS, 2: (1, 1)}
        bad_b = success({2: [(2, 1), (1, 1)], 3: [(4, 6), (4, 5), (4, 4)]}, 0.05)
        self.assertTrue(compose_selective_plan({2: [(2, 1), (1, 1)], 3: PATHS_B[3]}, s_t, goals, sorted(s_t), GRID).ok)
        self.assertFalse(compose_selective_plan({**PATHS_A, 2: [(2, 1), (1, 1)], 3: PATHS_B[3]}, s_t, goals,
                                                sorted(s_t), GRID).ok)
        p, _ = planner("PRIORITY_PACKING", {frozenset({0, 1}): A_OK, frozenset({2, 3}): bad_b})
        rec = record(trigger=(0,))
        p._run_ladder(rec, s_t, goals, GRID)
        outcomes = {tuple(e["group"]): e["outcome"] for e in rec.packing}
        self.assertEqual(outcomes[(0, 1)], "KEPT")
        self.assertTrue(outcomes[(2, 3)].startswith(("REJECTED_COMPOSE", "FAILED")))
        self.assertEqual(rec.executed_group, (0, 1))

    def test_all_groups_fail_falls_back_to_g_within_the_same_budget(self):
        glob = {a: [S_T[a]] if S_T[a] == GOALS[a] else None for a in S_T}
        p, g = planner("PRIORITY_PACKING", {}, global_result=MockReplanResult("timeout", None, 0.2))
        rec = record()
        res = p._run_ladder(rec, S_T, GOALS, GRID)
        self.assertEqual(len(p.subset_planner.calls), 2)                 # max_attempts 3 - 1 reserved
        self.assertEqual(len(g.calls), 1)                                # G fallback once
        self.assertNotEqual(res.status, "success")
        self.assertAlmostEqual(res.latency_sec, 0.01 + 0.01 + 0.2)       # every attempt charged
        del glob

    def test_attempt_budget_respected(self):
        wfg = WfgResult(edges=(), groups=((0, 1), (2, 3), (4,)))
        p, _ = planner("PRIORITY_PACKING", {frozenset({0, 1}): A_OK, frozenset({2, 3}): B_OK})
        rec = record(wfg=wfg)
        p._run_ladder(rec, S_T, GOALS, GRID)
        self.assertLessEqual(len(p.subset_planner.calls), TEST_BUDGET.max_attempts - 1)


if __name__ == "__main__":
    unittest.main()
