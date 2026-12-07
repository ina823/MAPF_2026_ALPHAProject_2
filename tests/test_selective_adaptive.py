"""Adaptive packing (selective_groups-v1) and event reset on progress
(progress-recall-v1). Mock CBS only. Defaults must reproduce v0 exactly.

Fixture: 10x7 open grid, five independent swap pairs on row bands 0-1, 2-3,
4-5, 6-7, 8-9 (pair k = agents 2k, 2k+1) -- every pair has a valid
conflict-free 2-agent plan that stays inside its own two rows.
"""

import unittest

import numpy as np

from scripts.run_selective_mock_dev import ScriptedGlobalPlanner, success
from src.common.deadlock_monitor import DeadlockMonitor
from src.hybrid.progress_recall import RECALL_SAME_EVENT_LIMIT, ProgressAwareRecallGuard, ProgressRecallConfig
from src.hybrid.selective_planner import SelectiveCallRecord, SelectiveConfig, SelectivePathValidator, SelectivePlanner
from src.hybrid.selective_safety import TriggerBudget
from src.hybrid.selective_shadow import ShadowMonitor
from src.hybrid.wfg import WfgResult
from tests.hybrid_mocks import MockReplanResult
from tests.test_selective_groups import GroupKeyedSubset

GRID = np.zeros((10, 7), dtype=np.int64)
S_T, GOALS, PATHS = {}, {}, {}
for k in range(5):
    r, a, b = 2 * k, 2 * k, 2 * k + 1
    S_T[a], GOALS[a] = (r, 0), (r, 2)
    S_T[b], GOALS[b] = (r, 2), (r, 0)
    PATHS[a] = [(r, 0), (r + 1, 0), (r + 1, 1), (r + 1, 2), (r, 2)]
    PATHS[b] = [(r, 2), (r, 1), (r, 0)]
PAIRS = [(2 * k, 2 * k + 1) for k in range(5)]
ANSWERS = {frozenset(p): success({a: PATHS[a] for a in p}, 0.05) for p in PAIRS}
BUDGET = TriggerBudget(total_time_ms=30000.0, max_attempts=3, level_timeout_ms={"L0": 10000.0, "L1": 10000.0, "G": 20000.0})


def planner(**kw):
    cfg = SelectiveConfig(ladder=("L0", "L1", "G"), budget=BUDGET, acknowledge_unverified_outside_policy=True,
                          group_policy="PRIORITY_PACKING", **kw)
    g = ScriptedGlobalPlanner(MockReplanResult("timeout", None, 0.2))
    return SelectivePlanner(g, ShadowMonitor(DeadlockMonitor()), cfg, subset_planner=GroupKeyedSubset(dict(ANSWERS))), g


def record(groups=PAIRS, stall=None, idx=1):
    rec = SelectiveCallRecord(call_index=idx, mode="OPT_IN")
    rec.wfg = WfgResult(edges=(), groups=tuple(tuple(g) for g in groups))
    rec.blocked = tuple(a for g in groups for a in g)
    rec.trigger_agents = ()
    rec.stall = stall or {}
    return rec


def run(p, rec):
    p.records.append(rec)
    return p._run_ladder(rec, S_T, GOALS, GRID)


class TestAdaptivePacking(unittest.TestCase):

    def test_default_is_v0_two_groups(self):
        p, _ = planner()
        run(p, record())
        self.assertEqual(len(p.subset_planner.calls), 2)              # max_attempts 3 - 1

    def test_pack_max_groups_raises_throughput_and_plan_is_valid(self):
        p, g = planner(pack_max_groups=4)
        rec = record()
        res = run(p, rec)
        self.assertEqual(len(p.subset_planner.calls), 4)
        self.assertEqual(rec.outcome, "EXECUTE:L0_PACKED")
        self.assertEqual(len(rec.executed_group), 8)
        self.assertEqual([e["outcome"] for e in rec.packing].count("SKIP:ATTEMPT_BUDGET"), 1)
        self.assertTrue(SelectivePathValidator(p)(GRID, S_T, GOALS, res.paths)[0])
        outside = set(S_T) - set(rec.executed_group)
        for a in outside:                                             # unprocessed pair held (WAIT)
            self.assertTrue(all(c == S_T[a] for c in res.paths[a]))
        self.assertEqual(g.calls, [])

    def test_small_first_order(self):
        groups = [(0, 1, 2), (3, 4), (5, 6, 7, 8), (9,)]
        p, _ = planner(pack_max_groups=8, pack_order="SMALL_FIRST")
        p.subset_planner.answers = {}
        run(p, record(groups=groups))
        sizes = [len(c["group"]) for c in p.subset_planner.calls]
        self.assertEqual(sizes, sorted(sizes))

    def test_priority_order_unchanged_by_default(self):
        groups = [(0, 1), (2, 3)]
        p, _ = planner(pack_max_groups=2)
        run(p, record(groups=groups, stall={2: 9}))
        self.assertEqual(p.subset_planner.calls[0]["group"], (2, 3))  # longest wait first

    def test_episode_attempt_cap_stops_without_call(self):
        p, g = planner(pack_max_groups=4, episode_attempt_cap=5)
        run(p, record(idx=1))                                          # 4 attempts used
        self.assertEqual(len(p.subset_planner.calls), 4)
        rec2 = record(idx=2)
        res2 = run(p, rec2)                                            # 1 left -> reserved for G -> no packing
        self.assertEqual(len(p.subset_planner.calls), 4)
        self.assertNotEqual(res2.status, "success")
        rec3 = record(idx=3)
        res3 = run(p, rec3)
        self.assertEqual(rec3.outcome, "SAFE_STOP:EPISODE_ATTEMPT_CAP")
        self.assertNotEqual(res3.status, "success")
        total = sum(len(r.attempts) for r in p.records)
        self.assertLessEqual(total, 5)

    def test_time_budget_exhaustion_stops_packing(self):
        slow = {frozenset(p): success({a: PATHS[a] for a in p}, 12.0) for p in PAIRS}   # 12 s each
        p, _ = planner(pack_max_groups=8)
        p.subset_planner.answers = slow
        rec = record()
        res = run(p, rec)
        self.assertLessEqual(len(p.subset_planner.calls), 3)          # 30 s request budget
        self.assertNotEqual(res.status, "success")                    # late successes are refused
        for e in rec.packing:
            self.assertNotEqual(e.get("outcome"), "KEPT")

    def test_timeout_group_not_executed(self):
        ans = dict(ANSWERS)
        ans[frozenset(PAIRS[0])] = MockReplanResult("timeout", None, 0.1)
        p, _ = planner(pack_max_groups=4)
        p.subset_planner.answers = ans
        rec = record()
        res = run(p, rec)
        self.assertNotIn(0, rec.executed_group)
        for a in PAIRS[0]:
            self.assertTrue(all(c == S_T[a] for c in res.paths[a]))

    def test_config_validation(self):
        for kw in ({"pack_max_groups": 0}, {"pack_max_groups": True}, {"pack_order": "BIG"},
                   {"episode_attempt_cap": 0}):
            with self.assertRaises(ValueError):
                SelectiveConfig(ladder=("L0", "L1", "G"), budget=BUDGET, acknowledge_unverified_outside_policy=True,
                                group_policy="PRIORITY_PACKING", **kw)
        with self.assertRaises(ValueError):                           # packing options need packing
            SelectiveConfig(ladder=("L0", "L1", "G"), budget=BUDGET, acknowledge_unverified_outside_policy=True,
                            group_policy="TRIGGER_COMPONENT", pack_max_groups=4)


class TestEventResetOnProgress(unittest.TestCase):
    GOALS2 = {0: (0, 3), 1: (2, 3)}
    GRID2 = np.zeros((3, 4), dtype=np.int64)
    EV = {"reason": "TRIGGER_PARTIAL_CANDIDATE", "extra_event": {"group": [0, 1]}}

    def _guard(self, reset):
        g = ProgressAwareRecallGuard(ProgressRecallConfig(99, 2, event_reset_on_progress=reset))
        g.reset(self.GOALS2, self.GRID2)
        return g

    def _call(self, g, t, pos):
        ev = g.evaluate(t, pos, self.EV, len(g.committed))
        if ev["refusal"] is None:
            g.commit(ev)
        return ev

    def test_default_blocks_third_call_of_same_event(self):
        g = self._guard(False)
        self._call(g, 1, {0: (0, 0), 1: (2, 0)})
        self._call(g, 3, {0: (0, 1), 1: (2, 0)})
        self.assertEqual(self._call(g, 5, {0: (0, 2), 1: (2, 0)})["refusal"], RECALL_SAME_EVENT_LIMIT)

    def test_reset_allows_repeat_only_with_progress(self):
        g = self._guard(True)
        self._call(g, 1, {0: (0, 0), 1: (2, 0)})
        self._call(g, 3, {0: (0, 1), 1: (2, 0)})                       # progress
        ev = self._call(g, 5, {0: (0, 2), 1: (2, 0)})                  # progress again -> allowed
        self.assertIsNone(ev["refusal"])
        self.assertTrue(ev["event_counts_reset"])
        self.assertEqual(self._call(g, 7, {0: (0, 2), 1: (2, 0)})["refusal"], None)   # 2nd since reset
        self.assertEqual(self._call(g, 9, {0: (0, 2), 1: (1, 0)})["refusal"], RECALL_SAME_EVENT_LIMIT)  # no progress

    def test_validation(self):
        with self.assertRaises(ValueError):
            ProgressRecallConfig(2, 2, event_reset_on_progress="yes")


if __name__ == "__main__":
    unittest.main()
