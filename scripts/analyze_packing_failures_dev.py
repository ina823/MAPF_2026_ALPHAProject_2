"""READ-ONLY: why do Selective packing / component runs stop on 32-agent DEV
instances?  Uses only finished run directories (result.json); no solver call.

Per run (request = one CBS request of the Runner):
  groups_at_request     WFG groups rebuilt at that request (count, sizes)
  processed / unprocessed  packing entries KEPT / FAILED / REJECTED vs SKIP:ATTEMPT_BUDGET
  attempts              solver attempts and their statuses / latency
  goal_at_request       robots at goal when the request was made
  cbs_ms_cum            cumulative CBS ms charged before the request
  repeat_same_group     a WFG group equal to a group KEPT in an earlier request
  regroup_after_kept    a group sharing agents with the group(s) executed in the
                        previous request (re-deadlock of just re-planned robots)
  from_held_outside     a group containing agents held (WAIT) in the previous
                        CBS window and not executed in it
  starvation            longest run of consecutive requests in which an agent set
                        was a candidate but not processed
Stop classification:
  SOLVER      the run ended on a solver failure (CBS_TIMEOUT / ladder exhausted)
  CALL_CAP    RECALL_LIMIT_EXCEEDED (episode request cap)
  GUARD       RECALL_SAME_EVENT_LIMIT / RECALL_NO_PROGRESS_LIMIT
  TIME_BUDGET CBS_TIME_BUDGET_EXCEEDED
  STEP_LIMIT  TIMEOUT (max_steps)

    python -m scripts.analyze_packing_failures_dev <batch_dir> [...] --variant V [...] --robots 32 --out <json>
"""

from __future__ import annotations

import argparse
import json
from collections import Counter
from pathlib import Path

STOP_CLASS = {"CBS_TIMEOUT": "SOLVER", "RECALL_LIMIT_EXCEEDED": "CALL_CAP", "RECALL_SAME_EVENT_LIMIT": "GUARD",
              "RECALL_NO_PROGRESS_LIMIT": "GUARD", "CBS_TIME_BUDGET_EXCEEDED": "TIME_BUDGET"}


def analyse(d):
    goals = {k: tuple(v) for k, v in d["goals"].items()}
    traj = d["trajectory"]

    def at_goal(t):
        fr = traj[min(t, len(traj) - 1)]
        return sum(tuple(fr[a]) == goals[a] for a in goals)

    rv = d["dev_settings"].get("recall_variant") or {}
    reqs = rv.get("selective_requests") or []
    n = len(goals)
    cum = 0.0
    out_reqs = []
    kept_sets, prev_exec, prev_held = [], set(), set()
    skipped_run = Counter()
    starvation = 0
    repeat_same = regroup = from_held = 0
    for r in reqs:
        groups = [tuple(g) for g in (r.get("wfg_groups") or [])]
        pk = r.get("packing") or []
        oc = Counter((e.get("outcome") or "").split(":")[0] for e in pk)
        att = r.get("attempts") or []
        lat = sum(a["latency_ms"] or 0 for a in att)
        ex = set(r.get("executed_group") or [])
        rs = sum(1 for g in groups if g in kept_sets)
        rg = sum(1 for g in groups if set(g) & prev_exec)
        fh = sum(1 for g in groups if set(g) & (prev_held - prev_exec))
        repeat_same += rs
        regroup += rg
        from_held += fh
        processed = {tuple(e["group"]) for e in pk if not (e.get("outcome") or "").startswith("SKIP")}
        for g in groups:
            if g in processed or set(g) & ex:
                skipped_run[g] = 0
            else:
                skipped_run[g] += 1
                starvation = max(starvation, skipped_run[g])
        out_reqs.append({
            "t": r["trigger_t"], "outcome": r["outcome"], "groups": len(groups),
            "group_sizes": sorted((len(g) for g in groups), reverse=True),
            "packing": dict(oc), "attempts": len(att),
            "attempt_status": dict(Counter(f"{a['level']}:{a['status']}" for a in att)),
            "attempt_ms": round(lat, 1), "cbs_ms_cum_before": round(cum, 1),
            "goal_at_request": at_goal(r["trigger_t"]), "executed": len(ex),
            "repeat_same_group": rs, "regroup_after_kept": rg, "from_held_outside": fh,
        })
        cum += lat
        kept_sets += [tuple(sorted(e["group"])) for e in pk if e.get("outcome") == "KEPT"]
        prev_exec = ex
        prev_held = set(range(n)) - ex
    stop = d.get("stop_reason")
    att_all = [a for r in reqs for a in r.get("attempts") or []]
    st = Counter(a["status"] for a in att_all)
    return {
        "scenario": Path(d["scenario"]).name, "termination": d["termination"], "stop_reason": stop,
        "stop_class": "SUCCESS" if d["termination"] == "SUCCESS" else STOP_CLASS.get(stop, "STEP_LIMIT" if d["termination"] == "TIMEOUT" else "OTHER"),
        "steps": d["steps"], "agents_at_goal": at_goal(d["steps"]), "n": n,
        "requests": len(reqs), "solver_attempts": len(att_all), "attempt_status": dict(st),
        "solver_success_ratio": round(st.get("success", 0) / len(att_all), 3) if att_all else None,
        "cbs_ms_total": round(sum(a["latency_ms"] or 0 for a in att_all), 1),
        "time_budget_left_ms": round(float(((rv.get("rearm_config_applied") or {}).get("cbs_time_budget_ms") or 60000.0))
                                     - sum(a["latency_ms"] or 0 for a in att_all), 1),
        "first_trigger_groups": out_reqs[0]["groups"] if out_reqs else None,
        "unprocessed_group_entries": sum(x["packing"].get("SKIP", 0) for x in out_reqs),
        "repeat_same_group": repeat_same, "regroup_after_kept": regroup, "from_held_outside": from_held,
        "max_consecutive_skips": starvation,
        "goal_curve": [at_goal(t) for t in range(0, d["steps"] + 1, 5)],
        "requests_detail": out_reqs,
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("batches", nargs="+")
    ap.add_argument("--variant", action="append", required=True)
    ap.add_argument("--robots", type=int, default=None)
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    res = []
    for b in a.batches:
        for v in a.variant:
            for p in sorted(Path(b).glob(f"runs/{v}/*/result.json")):
                d = json.loads(p.read_text(encoding="utf-8"))
                if a.robots is not None and len(d["goals"]) != a.robots:
                    continue
                x = analyse(d)
                x.update(batch=Path(b).name, variant=v)
                res.append(x)
                print(f"{x['scenario'][9:17]:8s} {v:22s} {x['stop_class']:9s} t={x['steps']:3d} goal={x['agents_at_goal']}/{x['n']} "
                      f"req={x['requests']} att={x['solver_attempts']} ok={x['solver_success_ratio']} cbs={x['cbs_ms_total']:.0f} "
                      f"first_groups={x['first_trigger_groups']} unproc={x['unprocessed_group_entries']} "
                      f"rep={x['repeat_same_group']} regroup={x['regroup_after_kept']} held={x['from_held_outside']} "
                      f"starv={x['max_consecutive_skips']} curve={x['goal_curve']}")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(res, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
