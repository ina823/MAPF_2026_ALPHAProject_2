"""DEV: recall-limit sensitivity + progress-aware recall experiment runner.

Runs named variants (method + optional recall overrides) on scenarios through
the unchanged ``src.compare.common_runner.run_method`` (same run directories,
logs and result.json as run_compare_batch), then writes

    <out-dir>/runs/<variant>/<run_id>/  per run (as run_compare_batch; one subdir per
                                        variant so same-second run ids cannot collide)
    <out-dir>/runs.csv / runs.json  one row per (scenario, variant, repeat)
    <out-dir>/manifest.json         command, versions, hashes, variant table

All results are DEVELOPMENT evidence: DEV scenarios only, one instance per
scenario; repeats of one instance measure wall-clock variation only and are
NOT independent samples. Every run is kept (failures / timeouts included).

Usage (repo root, PYTHONHASHSEED=0):
    python -m scripts.run_recall_policy_dev --solver-root <cbs> \
        --scenario scenarios/warehouse_v3_dev/scenario_wh8a_9x8.json \
        --variant SEL_N2 --variant SEL_N3 ... --repeats 1 --out-dir outputs/...
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path

from src.compare.common_runner import (
    GLOBAL_HYBRID_DEV_H3_REARM,
    IL_ONLY,
    PURE_CBS_DEV_SINGLE_PLAN,
    SAFETY_ONLY_DEV_K2,
    SELECTIVE_HYBRID_DEV,
    RunSpec,
    run_method,
)

PA = {"max_no_progress_calls": 2, "max_calls_per_event": 2}   # DEV candidate values

# name -> (method, rearm_overrides, progress_recall, description)
VARIANTS = {
    "IL_ONLY": (IL_ONLY, None, None, "IL only"),
    "SAFETY_ONLY": (SAFETY_ONLY_DEV_K2, None, None, "IL + Safety-only K2"),
    "PURE_CBS": (PURE_CBS_DEV_SINGLE_PLAN, None, None, "one global CBS at t=0"),
    "GLOBAL_N2": (GLOBAL_HYBRID_DEV_H3_REARM, None, None, "Global Hybrid H3_REARM, shared default (max_cbs_calls=2)"),
    "SEL_N2": (SELECTIVE_HYBRID_DEV, None, None, "Selective DEV, shared default (max_cbs_calls=2) = baseline"),
}
for n in (3, 4, 6, 8):
    VARIANTS[f"GLOBAL_N{n}"] = (GLOBAL_HYBRID_DEV_H3_REARM, {"max_cbs_calls": n}, None,
                                f"Global Hybrid, fixed max_cbs_calls={n}")
    VARIANTS[f"SEL_N{n}"] = (SELECTIVE_HYBRID_DEV, {"max_cbs_calls": n}, None,
                             f"Selective, fixed max_cbs_calls={n}")
DEFER = {}   # variant name -> defer_cooldown (separate DEV option, default False)
for n in (6, 8):
    VARIANTS[f"SEL_PA{n}"] = (SELECTIVE_HYBRID_DEV, {"max_cbs_calls": n}, dict(PA),
                              f"Selective progress-aware: abs cap {n}, no-progress streak<=2, per-event<=2")
    VARIANTS[f"GLOBAL_PA{n}"] = (GLOBAL_HYBRID_DEV_H3_REARM, {"max_cbs_calls": n}, dict(PA),
                                 f"Global progress-aware: abs cap {n}, no-progress streak<=2, per-event<=2")
for base in ("SEL_N2", "SEL_N3", "SEL_N4", "GLOBAL_N2", "SEL_N6", "SEL_PA6", "GLOBAL_N6", "GLOBAL_PA6", "SEL_N8", "SEL_PA8", "GLOBAL_N8", "GLOBAL_PA8"):
    m, ov, pa, desc = VARIANTS[base]
    VARIANTS[base + "_DEFER"] = (m, ov, pa, desc + " + cooldown deferral (separate option)")
    DEFER[base + "_DEFER"] = True

GROUPS = {}   # variant name -> SelectiveConfig group options (selective_groups-v0)
for n in (6, 12):
    if f"SEL_PA{n}" not in VARIANTS:
        VARIANTS[f"SEL_PA{n}"] = (SELECTIVE_HYBRID_DEV, {"max_cbs_calls": n}, dict(PA),
                                  f"Selective progress-aware: abs cap {n}, no-progress streak<=2, per-event<=2")
        VARIANTS[f"GLOBAL_PA{n}"] = (GLOBAL_HYBRID_DEV_H3_REARM, {"max_cbs_calls": n}, dict(PA),
                                     f"Global progress-aware: abs cap {n}, no-progress streak<=2, per-event<=2")
    for base in (f"SEL_PA{n}", f"GLOBAL_PA{n}"):
        m, ov, pa, desc = VARIANTS[base]
        VARIANTS.setdefault(base + "_DEFER", (m, ov, pa, desc + " + cooldown deferral (separate option)"))
        DEFER[base + "_DEFER"] = True
    for tag, opts, what in (
            ("COMP", {"group_policy": "TRIGGER_COMPONENT"}, "L0 = Trigger component (else priority group)"),
            ("PACK", {"group_policy": "PRIORITY_PACKING"}, "priority packing of independent groups"),
            ("COMPB", {"group_policy": "TRIGGER_COMPONENT", "blocker_expansion": True, "blocker_depth": 2},
             "Trigger component + verified blocker expansion (L1)"),
            ("PACKB", {"group_policy": "PRIORITY_PACKING", "blocker_expansion": True, "blocker_depth": 2},
             "priority packing + verified blocker expansion (L1)")):
        name = f"SEL_{tag}_PA{n}_DEFER"
        VARIANTS[name] = (SELECTIVE_HYBRID_DEV, {"max_cbs_calls": n}, dict(PA),
                          f"Selective {what}; recall budget = SEL_PA{n}_DEFER")
        DEFER[name] = True
        GROUPS[name] = opts

# -- adaptive round (selective_groups-v1 / progress-recall-v1); every variant keeps the
#    same time budgets, cooldown 2 + deferral, progress guard (2 no-progress, 2 per event)
PA_ER = dict(PA, event_reset_on_progress=True)
for n in (6, 12, 24, 48):
    if f"GLOBAL_PA{n}_DEFER" not in VARIANTS:
        VARIANTS[f"GLOBAL_PA{n}_DEFER"] = (GLOBAL_HYBRID_DEV_H3_REARM, {"max_cbs_calls": n}, dict(PA),
                                           f"Global progress-aware: abs cap {n} + cooldown deferral")
        DEFER[f"GLOBAL_PA{n}_DEFER"] = True
    VARIANTS[f"GLOBAL_PA{n}_DEFER_ER"] = (GLOBAL_HYBRID_DEV_H3_REARM, {"max_cbs_calls": n}, dict(PA_ER),
                                          f"Global cap {n}, event reset on progress")
    DEFER[f"GLOBAL_PA{n}_DEFER_ER"] = True
    for g in (2, 4, 8):
        for sf in (False, True):
            for er in (False, True):
                name = f"SEL_PACK_N{n}_G{g}" + ("_SF" if sf else "") + ("_ER" if er else "")
                VARIANTS[name] = (SELECTIVE_HYBRID_DEV, {"max_cbs_calls": n}, dict(PA_ER if er else PA),
                                  f"packing: request cap {n}, {g} groups/request"
                                  + (", small-first" if sf else "") + (", event reset on progress" if er else ""))
                DEFER[name] = True
                GROUPS[name] = {"group_policy": "PRIORITY_PACKING", "pack_max_groups": g,
                                **({"pack_order": "SMALL_FIRST"} if sf else {})}
for a_cap in (12, 24, 48):
    for g in (4, 8):
        name = f"SEL_PACK_N48_G{g}_A{a_cap}"
        VARIANTS[name] = (SELECTIVE_HYBRID_DEV, {"max_cbs_calls": 48}, dict(PA),
                          f"packing {g} groups/request, request cap 48, EPISODE solver-attempt cap {a_cap} "
                          f"(matched to GLOBAL_PA{a_cap}_DEFER: one attempt per call)")
        DEFER[name] = True
        GROUPS[name] = {"group_policy": "PRIORITY_PACKING", "pack_max_groups": g, "episode_attempt_cap": a_cap}

CSV_FIELDS = [
    "scenario", "num_agents", "variant", "method", "repeat", "run_id",
    "termination", "stop_reason", "success", "agents_at_goal", "goal_ratio",
    "steps", "makespan_success_only",
    "executed_vertex_collisions", "executed_edge_collisions",
    "blocked_vertex_conflicts", "blocked_edge_conflicts", "blocked_agent_steps", "wait_count",
    "cbs_requests", "cbs_requests_accepted", "solver_attempts", "solver_attempts_success",
    "subset_attempts", "g_level_attempts", "full_agent_solver_calls",
    "cbs_latency_ms_total", "episode_wall_ms",
    "replanned_agents_per_request", "replanned_ratio_mean",
    "agents_sum_over_attempts", "executed_groups", "attempt_levels",
    "max_cbs_calls_applied", "cooldown_steps_applied", "cbs_time_budget_ms_applied",
    "progress_recall", "defer_cooldown", "deferred_triggers", "guard_evaluations",
    "h_exec_applied", "group_policy", "blocker_expansion",
    "sum_of_costs_success_only", "outside_wait_agent_steps", "group_size_mean", "group_size_max",
    "retriggers_after_first_request", "retriggers_on_replanned_agents", "level_outcomes",
    "packing_requests", "packing_groups_kept", "g_fallback_after_subset",
]


def _git(cwd, *args):
    try:
        return subprocess.run(["git", *args], cwd=cwd, capture_output=True, text=True, check=True).stdout.strip()
    except Exception as exc:  # noqa: BLE001
        return f"UNKNOWN:{type(exc).__name__}"


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def executed_collisions(trajectory):
    """Collisions that actually happened (positions), not blocked attempts."""
    v = e = 0
    for t in range(1, len(trajectory)):
        cur, prev = trajectory[t], trajectory[t - 1]
        cells = [tuple(p) for p in cur.values()]
        v += len(cells) - len(set(cells))
        ids = list(cur)
        for i, a in enumerate(ids):
            for b in ids[i + 1:]:
                if tuple(cur[a]) == tuple(prev[b]) and tuple(cur[b]) == tuple(prev[a]) and tuple(cur[a]) != tuple(prev[a]):
                    e += 1
    return v, e


def metrics(rec, variant, repeat, wall_ms):
    method, overrides, pa, _ = VARIANTS[variant]
    n = len(rec.agent_ids)
    final = rec.trajectory[-1]
    at_goal = sum(tuple(final[a]) == tuple(rec.goals[a]) for a in rec.goals)
    ev, ee = executed_collisions(rec.trajectory)
    summ = {}
    sp = list(Path(rec.run_dir).glob("*_summary.csv"))
    if sp:
        with sp[0].open(encoding="utf-8") as fh:
            summ = next(csv.DictReader(fh))
    calls = rec.cbs_calls
    pcs = rec.planner_calls
    if method == SELECTIVE_HYBRID_DEV:
        levels = [c.get("level") for c in pcs]
        groups_all = [list(c.get("group") or []) for c in pcs]
        executed = {}
        for c in pcs:
            if str(c.get("request_outcome", "")).startswith("EXECUTE:") and c.get("status") == "success":
                executed[c["request_index"]] = list(c.get("group") or [])
        exec_groups = [executed[k] for k in sorted(executed)]
        reqs = (rec.dev_settings.get("recall_variant") or {}).get("selective_requests")
        if reqs is not None:   # per request (a packed request executes the union of its kept groups)
            exec_groups = [list(r["executed_group"]) for r in reqs
                           if str(r.get("outcome", "")).startswith("EXECUTE") and r.get("executed_group")]
        subset = sum(lv in ("L0", "L1") for lv in levels)
        g_att = sum(lv == "G" for lv in levels)
        full_calls = g_att
        agents_sum = sum(len(g) for g in groups_all)
    else:
        levels = ["G"] * len(pcs)
        exec_groups = [list(range(n)) for c in calls if c.get("accepted")]
        subset, g_att = 0, 0
        full_calls = len(pcs)
        agents_sum = n * len(pcs)
    sizes = [len(g) for g in exec_groups]
    rv = rec.dev_settings.get("recall_variant") or {}
    # sum of costs (success only): per agent, steps until it reaches its goal for the last time
    soc = None
    if rec.termination == "SUCCESS":
        soc = 0
        for a in rec.goals:
            last_off = max((t for t, fr in enumerate(rec.trajectory) if tuple(fr[a]) != tuple(rec.goals[a])),
                           default=-1)
            soc += last_off + 1
    # outside agents held (WAIT) during CBS windows: window length x agents outside the executed group
    windows, cur = [], 0
    for e in rec.cbs_exec_trace:
        if e["k"] == 1 and cur:
            windows.append(cur)
            cur = 0
        cur += 1
    if cur:
        windows.append(cur)
    outside_wait = sum(w * (n - len(g)) for w, g in zip(windows, exec_groups))
    trig = rv.get("triggers") or []
    first_req = min((x["t"] for x in trig if x.get("outcome") == "CBS_REQUEST"), default=None)
    re_all = [x for x in trig if first_req is not None and x["t"] > first_req]
    replanned_before = []
    on_replanned = 0
    req_t = [x["t"] for x in trig if x.get("outcome") == "CBS_REQUEST"]
    for x in re_all:
        prev = {a for t0, g in zip(req_t, exec_groups) if t0 < x["t"] for a in g}
        grp = set(((x.get("extra_event") or {}).get("group")) or range(n))
        on_replanned += bool(prev & grp)
    level_out = {}
    pack_req = pack_kept = g_after_subset = 0
    for r in rv.get("selective_requests") or []:
        for a in r["attempts"]:
            k = f"{a['level']}:{a['status']}"
            level_out[k] = level_out.get(k, 0) + 1
        if r.get("packing"):
            pack_req += 1
            pack_kept += sum(1 for e in r["packing"] if e.get("outcome") == "KEPT")
        lv = [a["level"] for a in r["attempts"]]
        if "G" in lv and any(l in ("L0", "L1") for l in lv):
            g_after_subset += 1
    all_sizes = [len(g) for g in (groups_all if method == SELECTIVE_HYBRID_DEV else [range(n)] * len(pcs))]
    lat = [c.get("latency_ms") for c in calls]
    rearm = (rec.dev_settings.get("recall_variant") or {}).get("rearm_config_applied") \
        or rec.dev_settings.get("rearm_limits") or {}
    guard = (rec.dev_settings.get("recall_variant") or {}).get("recall_guard")
    success = rec.termination == "SUCCESS"
    return {
        "scenario": Path(rec.scenario).name, "num_agents": n, "variant": variant, "method": method,
        "repeat": repeat, "run_id": rec.run_id,
        "termination": rec.termination, "stop_reason": rec.stop_reason, "success": success,
        "agents_at_goal": at_goal, "goal_ratio": round(at_goal / n, 4),
        "steps": rec.steps, "makespan_success_only": rec.steps if success else None,
        "executed_vertex_collisions": ev, "executed_edge_collisions": ee,
        "blocked_vertex_conflicts": int(summ.get("vertex_conflicts", 0) or 0),
        "blocked_edge_conflicts": int(summ.get("edge_conflicts", 0) or 0),
        "blocked_agent_steps": int(summ.get("blocked_count", 0) or 0),
        "wait_count": int(summ.get("wait_count", 0) or 0),
        "cbs_requests": len(calls),
        "cbs_requests_accepted": sum(bool(c.get("accepted")) for c in calls),
        "solver_attempts": len(pcs),
        "solver_attempts_success": sum(c.get("status") == "success" for c in pcs),
        "subset_attempts": subset, "g_level_attempts": g_att, "full_agent_solver_calls": full_calls,
        "cbs_latency_ms_total": None if any(v is None for v in lat) else round(sum(lat), 3),
        "episode_wall_ms": round(wall_ms, 1),
        "replanned_agents_per_request": sizes,
        "replanned_ratio_mean": round(sum(sizes) / len(sizes) / n, 4) if sizes else None,
        "agents_sum_over_attempts": agents_sum,
        "executed_groups": exec_groups, "attempt_levels": levels,
        "max_cbs_calls_applied": rearm.get("max_cbs_calls"),
        "cooldown_steps_applied": rearm.get("cooldown_steps"),
        "cbs_time_budget_ms_applied": rearm.get("cbs_time_budget_ms"),
        "progress_recall": pa,
        "defer_cooldown": DEFER.get(variant, False),
        "deferred_triggers": sum(1 for x in ((rec.dev_settings.get("recall_variant") or {}).get("triggers") or [])
                                 if x.get("outcome") == "DEFERRED_COOLDOWN"),
        "guard_evaluations": None if guard is None else guard.get("evaluations"),
        "h_exec_applied": rec.dev_settings.get("h_exec"),
        "group_policy": (rv.get("selective_groups") or {}).get("group_policy", "UNION") if method == SELECTIVE_HYBRID_DEV else None,
        "blocker_expansion": bool((rv.get("selective_groups") or {}).get("blocker_expansion", False)),
        "sum_of_costs_success_only": soc,
        "outside_wait_agent_steps": outside_wait,
        "group_size_mean": round(sum(all_sizes) / len(all_sizes), 3) if all_sizes else None,
        "group_size_max": max(all_sizes) if all_sizes else None,
        "retriggers_after_first_request": len(re_all),
        "retriggers_on_replanned_agents": on_replanned,
        "level_outcomes": level_out,
        "packing_requests": pack_req, "packing_groups_kept": pack_kept,
        "g_fallback_after_subset": g_after_subset,
    }


def calibrate(solver_root, work, k):
    """Fixed per-call cost estimate: k CBS calls on a trivial 1-agent, 1-step problem
    (same subprocess / YAML path as real calls). Recorded only; nothing subtracted."""
    import numpy as np
    from src.hybrid.cbs_runtime_bridge import CbsRuntimePlanner
    grid = np.zeros((3, 3), dtype=np.int64)
    lat = []
    for i in range(k):
        pl = CbsRuntimePlanner(solver_root=Path(solver_root), work_root=Path(work) / f"c{i:02d}", timeout_sec=30)
        r = pl({0: (0, 0)}, {0: (0, 1)}, grid)
        lat.append(None if getattr(r, "latency_sec", None) is None else r.latency_sec * 1000.0)
    ok = sorted(v for v in lat if v is not None)
    return {"calls": k, "latency_ms": lat, "median_ms": ok[len(ok) // 2] if ok else None,
            "note": "trivial problem: process start + YAML I/O + minimal search; an upper bound of fixed overhead"}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--solver-root", required=True)
    ap.add_argument("--scenario", action="append", required=True)
    ap.add_argument("--variant", action="append", required=True, choices=sorted(VARIANTS))
    ap.add_argument("--repeats", type=int, default=1)
    ap.add_argument("--max-steps", type=int, default=160)
    ap.add_argument("--cbs-timeout-sec", type=int, default=30)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--data-role", default="DEV")
    ap.add_argument("--h-exec", default=None,
                    help="int or FULL (= max_steps); applied to every Global/Selective hybrid variant of the batch")
    ap.add_argument("--cbs-calibration", type=int, default=0,
                    help="N trivial 1-agent CBS calls before the runs (fixed per-call overhead estimate)")
    a = ap.parse_args(argv)
    if os.environ.get("PYTHONHASHSEED") != "0":
        print("REFUSED: PYTHONHASHSEED must be '0'", file=sys.stderr)
        return 2
    h_exec = None if a.h_exec is None else (a.max_steps if str(a.h_exec).upper() == "FULL" else int(a.h_exec))
    out = Path(a.out_dir)
    if out.exists():
        print(f"REFUSED: {out} exists (never overwrite)", file=sys.stderr)
        return 2
    (out / "runs").mkdir(parents=True)
    repo = Path(__file__).resolve().parents[1]
    solver_repo = Path(a.solver_root).resolve().parents[1]
    manifest = {
        "created": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "command": [sys.executable, "-m", "scripts.run_recall_policy_dev", *(argv or sys.argv[1:])],
        "data_role": a.data_role,
        "note": "DEV evidence. Repeats of one instance are not independent samples.",
        "project_git": {"commit": _git(repo, "rev-parse", "HEAD"),
                        "dirty_files": _git(repo, "status", "--porcelain", "--untracked-files=no").splitlines(),
                        "diff_sha256": hashlib.sha256(_git(repo, "diff", "HEAD").encode()).hexdigest()},
        "solver_git": {"commit": _git(solver_repo, "rev-parse", "HEAD"),
                       "dirty": bool(_git(solver_repo, "status", "--porcelain", "--untracked-files=no"))},
        "solver_root": str(a.solver_root),
        "checkpoint_sha256": _sha(repo / "checkpoints" / "cnn_navhint.pt"),
        "scenarios": {s: _sha(s) for s in a.scenario},
        "max_steps": a.max_steps, "cbs_timeout_sec_default_methods": a.cbs_timeout_sec,
        "pythonhashseed": os.environ.get("PYTHONHASHSEED"),
        "python": sys.version.split()[0],
        "variants": {v: {"method": VARIANTS[v][0], "rearm_overrides": VARIANTS[v][1],
                         "progress_recall": VARIANTS[v][2], "defer_cooldown": DEFER.get(v, False),
                         "selective_groups": GROUPS.get(v),
                         "description": VARIANTS[v][3]} for v in a.variant},
        "repeats": a.repeats,
        "h_exec_override": h_exec,
        "runs": [],
    }
    if a.cbs_calibration > 0:
        manifest["cbs_calibration"] = calibrate(a.solver_root, out / "calibration", a.cbs_calibration)
    rows = []
    for scen in a.scenario:
        for rep in range(1, a.repeats + 1):
            for v in a.variant:
                method, ov, pa, _ = VARIANTS[v]
                spec = RunSpec(method=method, scenario=Path(scen), out_dir=out / "runs" / v, max_steps=a.max_steps,
                               solver_root=Path(a.solver_root), cbs_timeout_sec=a.cbs_timeout_sec,
                               rearm_overrides=ov, progress_recall=pa, defer_cooldown=DEFER.get(v, False),
                               selective_groups=GROUPS.get(v),
                               h_exec=h_exec if method in (GLOBAL_HYBRID_DEV_H3_REARM, SELECTIVE_HYBRID_DEV) else None)
                t0 = time.perf_counter()
                try:
                    rec = run_method(spec)
                except Exception as exc:  # recorded, never dropped
                    wall = (time.perf_counter() - t0) * 1000.0
                    row = {k: None for k in CSV_FIELDS}
                    row.update(scenario=Path(scen).name, variant=v, method=method, repeat=rep,
                               termination="RUNNER_ERROR", stop_reason=f"{type(exc).__name__}: {exc}",
                               episode_wall_ms=round(wall, 1))
                    rows.append(row)
                    print(f"{Path(scen).name:34s} {v:12s} r{rep} RUNNER_ERROR {exc}", flush=True)
                    continue
                wall = (time.perf_counter() - t0) * 1000.0
                row = metrics(rec, v, rep, wall)
                rows.append(row)
                manifest["runs"].append(rec.run_id)
                print(f"{row['scenario']:34s} {v:12s} r{rep} {row['termination']:9s} steps={row['steps']:3d} "
                      f"goal={row['agents_at_goal']}/{row['num_agents']} req={row['cbs_requests']} "
                      f"att={row['solver_attempts']} groups={row['executed_groups']} "
                      f"cbs_ms={row['cbs_latency_ms_total']} stop={row['stop_reason']}", flush=True)
    with (out / "runs.json").open("w", encoding="utf-8") as fh:
        json.dump(rows, fh, indent=1, default=str)
    with (out / "runs.csv").open("w", encoding="utf-8", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=CSV_FIELDS)
        w.writeheader()
        for r in rows:
            w.writerow({k: (json.dumps(r[k]) if isinstance(r.get(k), (list, dict)) else r.get(k)) for k in CSV_FIELDS})
    with (out / "manifest.json").open("w", encoding="utf-8") as fh:
        json.dump(manifest, fh, indent=1, default=str)
    return 0


if __name__ == "__main__":
    sys.exit(main())
