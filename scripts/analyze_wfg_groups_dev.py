"""READ-ONLY analysis: rebuild the Selective WFG / L0 / L1 / G decision at every
CBS request and refused trigger of finished runs, from their logs only.

No solver, no IL, no simulator step. Inputs per run directory:
  result.json        planner_calls (logged group per attempt), trajectory, goals,
                     dev_settings.recall_variant.triggers
  *_steps.csv        per (timestep, agent): current_*, intended_*, conflict_type
                     -> exactly the ShadowMonitor inputs (s_{t-1}, intended,
                        blocked = conflict_type != "none")
The WFG is rebuilt with the unchanged ``src.hybrid.wfg.build_wfg`` and the
level plans with the unchanged ``SelectivePlanner._level_plans`` (called with a
stand-in ``self`` that carries only ``config.ladder``). The rebuilt L0/L1 group
is compared with the group the solver was actually given (``matches_log``).

Counterfactual group rules are COMPUTED ONLY (no run uses them):
  drop_moving_occupy  drop ``occupy`` edges whose occupant itself moves (the
                      PENDING T7 rule in wfg.py; conservative edges)
  scc_only            groups = non-trivial strongly connected components of the
                      directed wait graph (occupy a->b, swap/contest both ways)

    python -m scripts.analyze_wfg_groups_dev <batch_dir> [...] --out <json>
"""

from __future__ import annotations

import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from scripts.run_il import load_scenario
from src.hybrid.selective_planner import SelectivePlanner, SelectiveCallRecord
from src.hybrid.selective_safety import l0_union_group
from src.hybrid.wfg import build_wfg

LADDER = ("L0", "L1", "G")


def steps_at(steps_csv: Path, t: int):
    cur, want, ct = {}, {}, {}
    with steps_csv.open(encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            if int(row["timestep"]) != t:
                continue
            a = int(row["agent_id"])
            cur[a] = (int(row["current_row"]), int(row["current_col"]))
            want[a] = (int(row["intended_row"]), int(row["intended_col"]))
            ct[a] = row["conflict_type"]
    return cur, want, ct


def components(nodes, und_edges):
    adj = defaultdict(set)
    for a, b in und_edges:
        adj[a].add(b)
        adj[b].add(a)
    seen, comps = set(), []
    for n in sorted(nodes):
        if n in seen:
            continue
        stack, comp = [n], []
        seen.add(n)
        while stack:
            x = stack.pop()
            comp.append(x)
            for y in adj[x]:
                if y not in seen:
                    seen.add(y)
                    stack.append(y)
        comps.append(sorted(comp))
    return comps


def sccs(nodes, directed):
    """Tarjan (iterative)."""
    adj = defaultdict(list)
    for a, b in directed:
        adj[a].append(b)
    index, low, on, st, out, idx = {}, {}, set(), [], [], [0]

    def strong(v):
        work = [(v, iter(adj[v]))]
        index[v] = low[v] = idx[0]
        idx[0] += 1
        st.append(v)
        on.add(v)
        while work:
            node, it = work[-1]
            nxt = next(it, None)
            if nxt is None:
                work.pop()
                if work:
                    low[work[-1][0]] = min(low[work[-1][0]], low[node])
                if low[node] == index[node]:
                    comp = []
                    while True:
                        w = st.pop()
                        on.discard(w)
                        comp.append(w)
                        if w == node:
                            break
                    out.append(sorted(comp))
            elif nxt not in index:
                index[nxt] = low[nxt] = idx[0]
                idx[0] += 1
                st.append(nxt)
                on.add(nxt)
                work.append((nxt, iter(adj[nxt])))
            elif nxt in on:
                low[node] = min(low[node], index[nxt])
    for v in sorted(nodes):
        if v not in index:
            strong(v)
    return out


def longest_occupy_chain(edges):
    nxt = defaultdict(list)
    for e in edges:
        if e.kind == "occupy":
            nxt[e.src].append(e.dst)
    best = 0
    memo = {}

    def depth(a, seen):
        if a in memo:
            return memo[a]
        d = 0
        for b in nxt[a]:
            if b not in seen:
                d = max(d, 1 + depth(b, seen | {b}))
        memo[a] = d
        return d
    for a in list(nxt):
        best = max(best, depth(a, {a}))
    return best


def analyse_trigger(grid, goals, cur, want, ct, s_t):
    blocked = tuple(sorted(a for a, c in ct.items() if c != "none"))
    wfg = build_wfg(cur, want, blocked, grid)
    agents = sorted(cur)
    kinds = defaultdict(int)
    for e in wfg.edges:
        kinds[e.kind + ("_moving_occupant" if e.kind == "occupy" and e.occupant_moves else "")] += 1
    und = [(e.src, e.dst) for e in wfg.edges]
    directed = []
    for e in wfg.edges:
        directed.append((e.src, e.dst))
        if e.kind in ("swap", "contest"):
            directed.append((e.dst, e.src))
    comps = [c for c in components(agents, und) if len(c) >= 2]
    und_static = [(e.src, e.dst) for e in wfg.edges if not (e.kind == "occupy" and e.occupant_moves)]
    comps_static = [c for c in components(agents, und_static) if len(c) >= 2]
    groups_static = [c for c in comps_static if set(c) & set(blocked)]
    scc = [c for c in sccs(agents, directed) if len(c) >= 2]
    rec = SelectiveCallRecord(call_index=0, mode="OPT_IN")
    rec.wfg = wfg
    stand_in = SimpleNamespace(   # the v0 UNION rule, exactly as the logged runs used it
        config=SimpleNamespace(ladder=LADDER, max_group_size=None, blocker_expansion=False, group_policy="UNION"),
        _select_l0=lambda r: l0_union_group(r.wfg.groups))
    plans = SelectivePlanner._level_plans(stand_in, rec, s_t, goals, np.array(grid, dtype=np.int64, copy=True))
    movers = [a for a in agents if want[a] != cur[a]]
    in_edges = sorted({a for e in wfg.edges for a in (e.src, e.dst)})
    return {
        "n_agents": len(agents), "movers": len(movers), "blocked": len(blocked), "blocked_ids": list(blocked),
        "wfg_nodes_in_edges": len(in_edges), "edge_counts": dict(kinds), "edges_total": len(wfg.edges),
        "components_ge2_sizes": sorted((len(c) for c in comps), reverse=True),
        "groups_sizes": sorted((len(g) for g in wfg.groups), reverse=True),
        "n_groups": len(wfg.groups),
        "L0_size": len(plans["L0"].group), "L0": list(plans["L0"].group),
        "L0_viable": plans["L0"].viable, "L0_skip": plans["L0"].skip_reason,
        "L0_goal_blocked": list(plans["L0"].goal_blocked), "L0_unreachable": list(plans["L0"].unreachable),
        "L1_size": len(plans["L1"].group), "L1_added": sorted(set(plans["L1"].group) - set(plans["L0"].group)),
        "L1_viable": plans["L1"].viable, "L1_skip": plans["L1"].skip_reason,
        "longest_occupy_chain": longest_occupy_chain(wfg.edges),
        "counterfactual_drop_moving_occupy_groups": sorted((len(g) for g in groups_static), reverse=True),
        "counterfactual_scc_groups": sorted((len(c) for c in scc), reverse=True),
    }


def run_dirs(batch):
    for rj in sorted(Path(batch).glob("runs/*/*/result.json")):
        d = json.loads(rj.read_text(encoding="utf-8"))
        if d["method"] == "SELECTIVE_HYBRID_DEV":
            yield rj.parent, d


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("batches", nargs="+")
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    out = []
    for b in a.batches:
        for rd, d in run_dirs(b):
            grid, starts, goals = load_scenario(d["scenario"])
            gl = {int(k): tuple(v) for k, v in d["goals"].items()}
            steps_csv = next(rd.glob("*_steps.csv"))
            logged = defaultdict(list)
            for c in d["planner_calls"]:
                logged[c["request_trigger_t"]].append((c["level"], list(c["group"] or []), c["status"]))
            trig = ((d["dev_settings"].get("recall_variant") or {}).get("triggers") or [])
            ts = sorted(set(logged) | {x["t"] for x in trig})
            for t in ts:
                cur, want, ct = steps_at(steps_csv, t)
                s_t = {int(k): tuple(v) for k, v in d["trajectory"][t].items()}
                res = analyse_trigger(grid, gl, cur, want, ct, s_t)
                tr = next((x for x in trig if x["t"] == t), {})
                ev = tr.get("extra_event") or {}
                res.update(batch=Path(b).name, run_id=d["run_id"], variant=rd.parent.name,
                           scenario=Path(d["scenario"]).name, t=t,
                           trigger_reason=tr.get("reason"), trigger_outcome=tr.get("outcome"),
                           partial_trigger_group=ev.get("group"),
                           logged_attempts=logged.get(t, []))
                first = logged.get(t, [None])[0]
                if first is not None and first[0] in ("L0", "L1"):
                    res["matches_log"] = sorted(first[1]) == sorted(res["L0"] if first[0] == "L0" else
                                                                    res["L0"] + res["L1_added"])
                elif first is not None:
                    res["matches_log"] = (not res["L0_viable"]) and (not res["L1_viable"])
                out.append(res)
                print(f"{res['scenario'][9:15]:6s} {res['variant']:14s} t={t:3d} n={res['n_agents']} mov={res['movers']} "
                      f"blk={res['blocked']} edges={res['edge_counts']} comps={res['components_ge2_sizes'][:4]} "
                      f"groups={res['groups_sizes'][:4]} L0={res['L0_size']}({res['L0_skip'] or 'ok'}) "
                      f"L1={res['L1_size']}({res['L1_skip'] or 'ok'}) chain={res['longest_occupy_chain']} "
                      f"T7={res['counterfactual_drop_moving_occupy_groups'][:4]} SCC={res['counterfactual_scc_groups'][:4]} "
                      f"log={[(x[0], len(x[1]), x[2]) for x in res['logged_attempts']]} match={res.get('matches_log')}")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(out, indent=1, default=str), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
