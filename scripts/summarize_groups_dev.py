"""Aggregate run_recall_policy_dev batches of the group-policy round (DEV).

Per (scenario, variant[, h_exec]): behaviour across repeats must be identical
(else flagged), wall-clock fields as median [min, max]. Per condition
(robots x aisle width x variant): instances counted ONCE each -- repeats are
never samples. Every run is kept, failures included.

    python -m scripts.summarize_groups_dev <batch_dir> [...] --static <static_report.json> [...] --out <dir>
"""

from __future__ import annotations

import argparse
import csv
import json
import statistics
from collections import OrderedDict, defaultdict
from pathlib import Path

BEHAVIOUR = ("termination", "stop_reason", "steps", "agents_at_goal", "cbs_requests", "solver_attempts",
             "executed_groups", "attempt_levels")
KEEP = ["termination", "stop_reason", "success", "agents_at_goal", "num_agents", "goal_ratio", "steps",
        "makespan_success_only", "sum_of_costs_success_only", "executed_vertex_collisions", "executed_edge_collisions",
        "blocked_vertex_conflicts", "blocked_edge_conflicts", "wait_count", "outside_wait_agent_steps",
        "cbs_requests", "cbs_requests_accepted", "solver_attempts", "solver_attempts_success",
        "subset_attempts", "g_level_attempts", "g_fallback_after_subset", "full_agent_solver_calls",
        "replanned_agents_per_request", "group_size_mean", "group_size_max", "agents_sum_over_attempts",
        "retriggers_after_first_request", "retriggers_on_replanned_agents", "deferred_triggers",
        "level_outcomes", "packing_requests", "packing_groups_kept", "h_exec_applied", "group_policy",
        "blocker_expansion", "max_cbs_calls_applied", "method"]


def med(vals):
    v = [x for x in vals if x is not None]
    if not v:
        return None, None, None
    return round(statistics.median(v), 1), round(min(v), 1), round(max(v), 1)


def load_static(paths):
    out = {}
    for p in paths:
        for c in json.loads(Path(p).read_text(encoding="utf-8"))["candidates"]:
            name = Path(c["scenario"]).name if c.get("scenario") else f"scenario_{c['slug']}.json"
            p_ = c["params"]
            out[name] = {"instance": c["candidate_id"], "grid": c.get("grid_shape"), "free_cells": c.get("free_cells"),
                         "density": c.get("density"), "obstacle_ratio": c.get("obstacle_ratio"),
                         "aisle_w": p_["aisle_w"], "width1_cells": c.get("width1_cells"),
                         "ood": (c.get("ood") or {}).get("ood_class")}
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("batches", nargs="+")
    ap.add_argument("--static", action="append", default=[])
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    static = load_static(a.static)
    static.setdefault("scenario_wh8a_9x8.json", {"instance": "WH8-A", "grid": [9, 8], "free_cells": 66,
                                                 "density": 0.1212, "obstacle_ratio": 0.0833, "aisle_w": 2,
                                                 "width1_cells": 0, "ood": "IN_RANGE"})
    rows = []
    for b in a.batches:
        man = json.loads((Path(b) / "manifest.json").read_text(encoding="utf-8"))
        groups = OrderedDict()
        for r in json.loads((Path(b) / "runs.json").read_text(encoding="utf-8")):
            groups.setdefault((r["scenario"], r["variant"]), []).append(r)
        for (scen, var), rs in groups.items():
            beh = {json.dumps([r.get(k) for k in BEHAVIOUR], default=str) for r in rs}
            r0 = rs[0]
            row = {"batch": Path(b).name, "commit": man["project_git"]["commit"][:8],
                   "dirty_files": len(man["project_git"]["dirty_files"]), "scenario": scen, "variant": var,
                   "n_repeats": len(rs), "behaviour_consistent": len(beh) == 1,
                   "calibration_median_ms": (man.get("cbs_calibration") or {}).get("median_ms")}
            row.update(static.get(scen, {}))
            row.update({k: r0.get(k) for k in KEEP})
            row["cbs_ms_median"], row["cbs_ms_min"], row["cbs_ms_max"] = med([r.get("cbs_latency_ms_total") for r in rs])
            row["wall_ms_median"], row["wall_ms_min"], row["wall_ms_max"] = med([r.get("episode_wall_ms") for r in rs])
            rows.append(row)
    # condition table: robots x aisle width x variant x h_exec -- one count per instance
    cond = defaultdict(list)
    for r in rows:
        cond[(r["num_agents"], r.get("aisle_w"), r["variant"], r.get("h_exec_applied"))].append(r)
    ctab = []
    for (n, w, v, h), rs in sorted(cond.items(), key=lambda kv: (kv[0][0], -(kv[0][1] or 0), kv[0][2], str(kv[0][3]))):
        succ = [r for r in rs if r["termination"] == "SUCCESS"]
        ctab.append({
            "robots": n, "aisle_w": w, "variant": v, "h_exec": h, "instances": len(rs),
            "instance_names": [r.get("instance") or r["scenario"] for r in rs],
            "success_instances": len(succ),
            "terminations": {t: sum(1 for r in rs if r["termination"] == t) for t in sorted({r["termination"] for r in rs})},
            "goal_ratio_mean": round(statistics.mean(r["goal_ratio"] for r in rs), 3),
            "makespan_success_median": statistics.median([r["makespan_success_only"] for r in succ]) if succ else None,
            "cbs_ms_median_over_instances": round(statistics.median([r["cbs_ms_median"] or 0 for r in rs]), 1),
            "group_size_mean_over_instances": (round(statistics.mean([r["group_size_mean"] for r in rs if r["group_size_mean"] is not None]), 2)
                                               if any(r["group_size_mean"] is not None for r in rs) else None),
            "group_size_max": max((r["group_size_max"] or 0) for r in rs),
            "cbs_requests_mean": round(statistics.mean(r["cbs_requests"] for r in rs), 2),
            "solver_attempts_mean": round(statistics.mean(r["solver_attempts"] for r in rs), 2),
            "executed_collisions_total": sum(r["executed_vertex_collisions"] + r["executed_edge_collisions"] for r in rs),
        })
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "runs_summary.json").write_text(json.dumps(rows, indent=1, default=str), encoding="utf-8")
    (out / "condition_summary.json").write_text(json.dumps(ctab, indent=1, default=str), encoding="utf-8")
    for name, data in (("runs_summary.csv", rows), ("condition_summary.csv", ctab)):
        keys = list(OrderedDict((k, None) for r in data for k in r))
        with (out / name).open("w", encoding="utf-8", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader()
            for r in data:
                w.writerow({k: (json.dumps(v) if isinstance(v, (list, dict)) else v) for k, v in r.items()})
    print(f"{len(rows)} run rows, {len(ctab)} condition rows -> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
