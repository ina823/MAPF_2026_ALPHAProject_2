"""Aggregate run_recall_policy_dev batches into per-(scenario, variant) summaries.

Repeats of one instance are aggregated as wall-clock variation only (median,
min, max); behavioural fields must be identical across repeats, otherwise the
row is flagged ``behaviour_consistent=False`` and every distinct outcome kept.

    python -m scripts.summarize_recall_policy_dev <batch_dir> [<batch_dir> ...] --out <dir>

Writes <out>/summary.csv and <out>/summary.json. Stdlib only.
"""

from __future__ import annotations

import argparse
import csv
import json
import statistics
from collections import OrderedDict
from pathlib import Path

BEHAVIOUR = ("termination", "stop_reason", "steps", "agents_at_goal", "cbs_requests", "solver_attempts",
             "executed_groups", "attempt_levels", "executed_vertex_collisions", "executed_edge_collisions")

FIELDS = [
    "batch", "scenario", "num_agents", "variant", "method", "n_repeats", "behaviour_consistent",
    "termination", "stop_reason", "agents_at_goal", "goal_ratio", "steps", "makespan_success_only",
    "executed_vertex_collisions", "executed_edge_collisions",
    "blocked_vertex_conflicts", "blocked_edge_conflicts", "blocked_agent_steps",
    "cbs_requests", "cbs_requests_accepted", "solver_attempts", "solver_attempts_success",
    "subset_attempts", "g_level_attempts", "full_agent_solver_calls",
    "cbs_ms_median", "cbs_ms_min", "cbs_ms_max", "wall_ms_median", "wall_ms_min", "wall_ms_max",
    "replanned_agents_per_request", "replanned_ratio_mean", "agents_sum_over_attempts",
    "deferred_triggers", "max_cbs_calls_applied", "defer_cooldown", "progress_recall", "executed_groups",
]


def _stats(vals):
    vals = [v for v in vals if v is not None]
    if not vals:
        return None, None, None
    return round(statistics.median(vals), 1), round(min(vals), 1), round(max(vals), 1)


def summarize(batch_dirs):
    out = []
    for b in batch_dirs:
        rows = json.loads((Path(b) / "runs.json").read_text(encoding="utf-8"))
        groups = OrderedDict()
        for r in rows:
            groups.setdefault((r["scenario"], r["variant"]), []).append(r)
        for (scen, var), rs in groups.items():
            beh = {json.dumps([r.get(k) for k in BEHAVIOUR], default=str) for r in rs}
            r0 = rs[0]
            s = {k: r0.get(k) for k in FIELDS if k in r0}
            cm, cmin, cmax = _stats([r.get("cbs_latency_ms_total") for r in rs])
            wm, wmin, wmax = _stats([r.get("episode_wall_ms") for r in rs])
            s.update(batch=Path(b).name, scenario=scen, variant=var, n_repeats=len(rs),
                     behaviour_consistent=len(beh) == 1,
                     cbs_ms_median=cm, cbs_ms_min=cmin, cbs_ms_max=cmax,
                     wall_ms_median=wm, wall_ms_min=wmin, wall_ms_max=wmax)
            if len(beh) > 1:
                s["distinct_outcomes"] = sorted(beh)
            out.append(s)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("batches", nargs="+")
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    rows = summarize(a.batches)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.json").write_text(json.dumps(rows, indent=1, default=str), encoding="utf-8")
    with (out / "summary.csv").open("w", encoding="utf-8", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS + ["distinct_outcomes"], extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({k: (json.dumps(v) if isinstance(v, (list, dict)) else v) for k, v in r.items()})
    print(f"{len(rows)} rows -> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
