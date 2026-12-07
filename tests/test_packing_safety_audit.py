"""Additional DEV safety checks for existing PRIORITY_PACKING.

Copy to tests/test_packing_safety_audit.py in MAPF_2026_ALPHAProject_2.
Run: python -m unittest tests.test_packing_safety_audit -v

Uses mock CBS only. Does not change planners, budgets or safety checks.
"""

import unittest

from scripts.run_selective_mock_dev import success
from tests.hybrid_mocks import MockReplanResult
from tests.test_selective_groups import (
    A_OK, B_OK, GOALS, GRID, PATHS_A, S_T, planner, record,
)
from src.hybrid.selective_planner import SelectivePathValidator
from src.hybrid.selective_compose import OUTSIDE_HELD, compose_selective_plan


class TestPackingAudit(unittest.TestCase):
    def test_one_request_two_solver_attempts_and_shared_latency(self):
        p, global_planner = planner(
            "PRIORITY_PACKING", {frozenset({0, 1}): A_OK, frozenset({2, 3}): B_OK}
        )
        rec = record(trigger=(2,))
        result = p._run_ladder(rec, S_T, GOALS, GRID)
        self.assertEqual(result.status, "success")
        self.assertEqual(len(rec.attempts), 2)
        self.assertEqual(len(p.subset_planner.calls), 2)
        self.assertEqual(len(global_planner.calls), 0)
        self.assertEqual({a.level for a in rec.attempts}, {"L0"})
        self.assertAlmostEqual(result.latency_sec, sum(a.latency_ms for a in rec.attempts) / 1000)
        self.assertLessEqual(len(rec.attempts), p.config.budget.max_attempts)
        self.assertTrue(SelectivePathValidator(p)(GRID, S_T, GOALS, result.paths)[0])

    def test_late_first_solver_success_does_not_execute_or_restart_budget(self):
        # First group returns a nominal path, but too late for the shared 1000ms budget.
        slow_a = success(PATHS_A, 1.20)
        p, global_planner = planner(
            "PRIORITY_PACKING", {frozenset({0, 1}): slow_a,
                                   frozenset({2, 3}): B_OK}
        )
        rec = record(trigger=(0,))
        result = p._run_ladder(rec, S_T, GOALS, GRID)
        self.assertNotEqual(result.status, "success")
        self.assertIsNone(result.paths)
        self.assertEqual(len(p.subset_planner.calls), 1)
        self.assertEqual(len(global_planner.calls), 0)
        self.assertEqual(rec.attempts[0].status, "timeout")
        self.assertTrue(rec.outcome.startswith("SAFE_STOP:"))

    def test_unknown_latency_is_not_treated_as_free_call(self):
        unknown_a = MockReplanResult(status="success", paths=PATHS_A, latency_sec=None)
        p, global_planner = planner(
            "PRIORITY_PACKING", {frozenset({0, 1}): unknown_a,
                                   frozenset({2, 3}): B_OK}
        )
        rec = record(trigger=(0,))
        result = p._run_ladder(rec, S_T, GOALS, GRID)
        self.assertNotEqual(result.status, "success")
        self.assertIsNone(result.paths)
        self.assertEqual(len(p.subset_planner.calls), 1)
        self.assertEqual(len(global_planner.calls), 0)
        self.assertIsNone(rec.attempts[0].latency_ms)

    def test_invalid_second_group_is_not_executed_with_first_group(self):
        # Group B provides a malformed agent set; group A remains valid.
        bad_b = success({2: [(4, 4), (4, 5), (4, 6)]}, 0.05)
        p, global_planner = planner(
            "PRIORITY_PACKING", {frozenset({0, 1}): A_OK,
                                   frozenset({2, 3}): bad_b}
        )
        rec = record(trigger=(0,))
        result = p._run_ladder(rec, S_T, GOALS, GRID)
        self.assertEqual(result.status, "success")
        self.assertEqual(rec.executed_group, (0, 1))
        self.assertEqual([e["outcome"] for e in rec.packing][0], "KEPT")
        self.assertTrue(rec.packing[1]["outcome"].startswith("FAILED:"))
        self.assertEqual(len(rec.attempts), 2)  # failed attempt still charged
        self.assertEqual(len(global_planner.calls), 0)
        self.assertTrue(all(c == S_T[2] for c in result.paths[2]))
        self.assertTrue(all(c == S_T[3] for c in result.paths[3]))
        self.assertTrue(SelectivePathValidator(p)(GRID, S_T, GOALS, result.paths)[0])

    def test_composed_plan_rejects_held_outside_goal_occupancy(self):
        # A moving group's goal is occupied by an outside agent held at its start.
        goals = dict(GOALS)
        goals[0] = S_T[4]
        path0 = [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2), (2, 3)]
        paths = {0: path0, 1: PATHS_A[1]}
        result = compose_selective_plan(paths, S_T, goals, sorted(S_T), GRID)
        self.assertFalse(result.ok)
        self.assertIsNone(result.full_paths)
        self.assertIn("Vertex conflict", result.reason)

    def test_composed_plan_marks_held_agents_not_necessarily_at_goal(self):
        result = compose_selective_plan(PATHS_A, S_T, GOALS, sorted(S_T), GRID)
        self.assertTrue(result.ok, result.reason)
        for agent in (2, 3, 4):
            self.assertEqual(result.goal_status[agent], OUTSIDE_HELD)
            self.assertTrue(all(cell == S_T[agent] for cell in result.full_paths[agent]))
        self.assertFalse(result.ends_all_at_goal)


if __name__ == "__main__":
    unittest.main()
