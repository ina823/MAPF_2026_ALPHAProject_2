"""DEV-only timing breakdown of the existing atb033 CBS subprocess pipeline.

Run from repository root:
  python -m scripts.profile_cbs_overhead_dev --solver-root third_party/multi_agent_path_planning/centralized/cbs --runs 5

No production source, solver, or safety behavior is modified. Results are
written under outputs/cbs_profile_<timestamp>/.
"""

from __future__ import annotations

import argparse
import json
import statistics
import subprocess
import sys
import time
from pathlib import Path
from unittest.mock import patch

import numpy as np

import src.cbs_adapter as ca
from src.hybrid.cbs_runtime_bridge import CbsRuntimePlanner


def ms(t: float) -> float:
    return round(t * 1000.0, 3)


def startup_baseline(code: str, repeats: int) -> dict:
    readings = []
    for _ in range(repeats):
        t0 = time.perf_counter()
        subprocess.run([sys.executable, "-c", code], check=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        readings.append(ms(time.perf_counter() - t0))
    return {"readings_ms": readings, "median_ms": round(statistics.median(readings), 3)}


def profile_one(solver_root: Path, work_root: Path) -> dict:
    timings: dict[str, float] = {}

    def timed(name: str, fn):
        def wrapper(*args, **kwargs):
            t0 = time.perf_counter()
            try:
                return fn(*args, **kwargs)
            finally:
                timings[name] = timings.get(name, 0.0) + (time.perf_counter() - t0)
        return wrapper

    originals = {
        "make_input_yaml": ca.create_atb033_input,
        "solver_wrapper": ca.run_atb033_cbs,
        "parse_output_yaml": ca.load_atb033_output,
        "subprocess": subprocess.run,
    }
    planner = CbsRuntimePlanner(solver_root=solver_root, work_root=work_root, timeout_sec=30)
    grid = np.zeros((3, 3), dtype=np.int64)
    with (
        patch.object(ca, "create_atb033_input", timed("make_input_yaml", originals["make_input_yaml"])),
        patch.object(ca, "run_atb033_cbs", timed("solver_wrapper", originals["solver_wrapper"])),
        patch.object(ca, "load_atb033_output", timed("parse_output_yaml", originals["parse_output_yaml"])),
        patch.object(subprocess, "run", timed("subprocess", originals["subprocess"])),
    ):
        started = time.perf_counter()
        result = planner({0: (0, 0)}, {0: (0, 1)}, grid)
        elapsed = time.perf_counter() - started

    # The solver_wrapper contains subprocess. Subtract it to avoid double-counting.
    write_read_ms = timings.get("solver_wrapper", 0.0) - timings.get("subprocess", 0.0)
    other_ms = elapsed - sum(timings.get(k, 0.0) for k in
                             ("make_input_yaml", "solver_wrapper", "parse_output_yaml"))
    return {
        "status": result.status,
        "error": result.error,
        "wall_total_ms": ms(elapsed),
        "make_input_yaml_ms": ms(timings.get("make_input_yaml", 0.0)),
        "solver_wrapper_yaml_and_checks_ms": ms(max(0.0, write_read_ms)),
        "child_process_ms": ms(timings.get("subprocess", 0.0)),
        "parse_output_yaml_ms": ms(timings.get("parse_output_yaml", 0.0)),
        "other_adapter_validation_ms": ms(max(0.0, other_ms)),
    }


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--solver-root", type=Path, required=True)
    p.add_argument("--runs", type=int, default=5)
    p.add_argument("--startup-runs", type=int, default=10)
    args = p.parse_args()
    if args.runs < 1 or args.startup_runs < 1:
        p.error("runs and startup-runs must be >= 1")
    if not (args.solver_root / "cbs.py").is_file():
        p.error(f"CBS solver is missing: {args.solver_root / 'cbs.py'}")

    out = Path("outputs") / f"cbs_profile_{time.strftime('%Y%m%d_%H%M%S')}"
    out.mkdir(parents=True, exist_ok=False)
    data = {
        "note": "DEV profiling. child_process_ms includes interpreter startup/imports, CBS search, and output writing; NOT solver-search-only time.",
        "python_startup": startup_baseline("pass", args.startup_runs),
        "python_import_yaml_numpy": startup_baseline("import yaml, numpy", args.startup_runs),
        "solver_calls": [],
    }
    for i in range(args.runs):
        rec = profile_one(args.solver_root.resolve(), out / f"call_{i + 1:02d}")
        rec["run"] = i + 1
        data["solver_calls"].append(rec)
        print(f"Run {i + 1}: status={rec['status']}, total={rec['wall_total_ms']} ms, "
              f"child={rec['child_process_ms']} ms, "
              f"YAML+wrapper={rec['make_input_yaml_ms'] + rec['solver_wrapper_yaml_and_checks_ms'] + rec['parse_output_yaml_ms']:.3f} ms",
              flush=True)
        if rec["status"] != "success":
            print(f"Non-success: {rec['error']}", file=sys.stderr)

    keys = ["wall_total_ms", "make_input_yaml_ms", "solver_wrapper_yaml_and_checks_ms",
            "child_process_ms", "parse_output_yaml_ms", "other_adapter_validation_ms"]
    successes = [r for r in data["solver_calls"] if r["status"] == "success"]
    data["medians_success_ms"] = {
        k: round(statistics.median(r[k] for r in successes), 3) if successes else None
        for k in keys
    }
    output = out / "profile.json"
    output.write_text(json.dumps(data, ensure_ascii=False, indent=2, default=str), encoding="utf-8")
    print("\nPYTHON STARTUP MEDIAN:", data["python_startup"]["median_ms"], "ms")
    print("PYTHON + YAML/NUMPY IMPORT MEDIAN:", data["python_import_yaml_numpy"]["median_ms"], "ms")
    print("CBS PIPELINE MEDIANS (SUCCESS ONLY):")
    print(json.dumps(data["medians_success_ms"], indent=2))
    print("Saved:", output)
    return 0 if len(successes) == args.runs else 1


if __name__ == "__main__":
    raise SystemExit(main())
