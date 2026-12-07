"""DEV-only unit checks for opt-in verified CBS success cache (real solver mocked)."""
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from src.cbs_runtime_adapter import CBSRuntimeResult
from src.hybrid.subset_cbs_adapter import SubsetCbsPlanner


START = {0: (0, 0), 1: (2, 0)}
GOAL = {0: (0, 2), 1: (2, 2)}
OUTSIDE = {2: (1, 4)}
PATHS = {0: [(0, 0), (0, 1), (0, 2)], 1: [(2, 0), (2, 1), (2, 2)]}
GRID = np.zeros((3, 5), dtype=np.int64)


class TestCBSSuccessCache(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.solver_root = self.root / "solver"
        self.solver_root.mkdir()
        (self.solver_root / "cbs.py").write_text("# dummy solver; actual calls mocked\n", encoding="utf-8")

    def planner(self, *, enabled):
        with mock.patch.dict(os.environ, {"CBS_REUSE_SUCCESS": "1" if enabled else "0"}):
            return SubsetCbsPlanner(solver_root=self.solver_root,
                                    work_root=self.root / "work",
                                    overhead_reserve_ms=20.0)

    @staticmethod
    def call(planner, *, outside=OUTSIDE):
        return planner(START, GOAL, GRID, outside=outside, timeout_ms=400.0)

    def test_default_off_unchanged_two_real_attempts(self):
        p = self.planner(enabled=False)
        with mock.patch("src.hybrid.subset_cbs_adapter.run_cbs_runtime",
                        return_value=CBSRuntimeResult("success", PATHS, .01)) as run:
            a = self.call(p)
            b = self.call(p)
        self.assertEqual((a.status, b.status), ("success", "success"))
        self.assertEqual(run.call_count, 2)
        self.assertTrue(all(c["called"] for c in p.calls))

    def test_exact_repeat_reuses_verified_paths_without_solver(self):
        p = self.planner(enabled=True)
        with mock.patch("src.hybrid.subset_cbs_adapter.run_cbs_runtime",
                        return_value=CBSRuntimeResult("success", PATHS, .01)) as run:
            a = self.call(p)
            b = self.call(p)
        self.assertEqual((a.status, b.status), ("success", "success"))
        self.assertEqual(a.paths, b.paths)
        self.assertEqual(run.call_count, 1)
        self.assertEqual([c["called"] for c in p.calls], [True, False])
        self.assertEqual([c["cache_hit"] for c in p.calls], [False, True])
        self.assertTrue(all(c["cache_enabled"] for c in p.calls))

    def test_new_outside_position_invalidates_cache(self):
        p = self.planner(enabled=True)
        with mock.patch("src.hybrid.subset_cbs_adapter.run_cbs_runtime",
                        return_value=CBSRuntimeResult("success", PATHS, .01)) as run:
            a = self.call(p)
            b = self.call(p, outside={2: (1, 3)})
        self.assertEqual((a.status, b.status), ("success", "success"))
        self.assertEqual(run.call_count, 2)
        self.assertEqual([c["cache_hit"] for c in p.calls], [False, False])

    def test_invalid_result_never_cached(self):
        p = self.planner(enabled=True)
        bad = CBSRuntimeResult("success", {0: [(0, 0)], 1: PATHS[1]}, .01)
        with mock.patch("src.hybrid.subset_cbs_adapter.run_cbs_runtime", return_value=bad) as run:
            a = self.call(p)
            b = self.call(p)
        self.assertEqual((a.status, b.status), ("invalid_path", "invalid_path"))
        self.assertEqual(run.call_count, 2)

    def test_failure_never_cached(self):
        p = self.planner(enabled=True)
        failure = CBSRuntimeResult("timeout", None, .01, "simulated")
        with mock.patch("src.hybrid.subset_cbs_adapter.run_cbs_runtime", return_value=failure) as run:
            a = self.call(p)
            b = self.call(p)
        self.assertEqual((a.status, b.status), ("timeout", "timeout"))
        self.assertEqual(run.call_count, 2)


if __name__ == "__main__":
    unittest.main()
