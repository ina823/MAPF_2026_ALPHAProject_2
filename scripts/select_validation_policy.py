"""Apply the pre-registered Validation selection rule
(heldout/validation_v1/validation_protocol_v1.json) mechanically.

Input: unit directories of one Validation attempt (each with runs.json) and the
units_status.json of the guarded driver. Only units with status OK are used; if
any of the 18 instances is missing or not OK the selection is refused.

    python -m scripts.select_validation_policy --status <units_status.json> --out <json> <unit_dir> [...]
"""

import argparse
import json
import statistics
from pathlib import Path

CANDIDATES = [("C1", "SEL_PACK_N24_G4_SF_ER"), ("C2", "SEL_PACK_N24_G4_ER"),
              ("C3", "SEL_PACK_N24_G4"), ("C4", "SEL_PACK_N48_G4_SF_ER")]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("units", nargs="+")
    ap.add_argument("--status", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    status = json.loads(Path(a.status).read_text(encoding="utf-8"))["units"]
    rows = []
    for u in a.units:
        name = "VAL_" + Path(u).name
        st = status.get(name, {}).get("status")
        if st != "OK":
            raise SystemExit(f"REFUSED: {name} status {st!r} (every instance must be OK)")
        rows += json.loads((Path(u) / "runs.json").read_text(encoding="utf-8"))
    insts = sorted({r["scenario"] for r in rows})
    if len(insts) != 18:
        raise SystemExit(f"REFUSED: {len(insts)} instances, protocol needs 18")
    table = {}
    for cid, v in CANDIDATES:
        rs = {r["scenario"]: r for r in rows if r["variant"] == v}
        if set(rs) != set(insts):
            raise SystemExit(f"REFUSED: {v} missing instances")
        table[cid] = {
            "variant": v,
            "collisions": sum(r["executed_vertex_collisions"] + r["executed_edge_collisions"] for r in rs.values()),
            "solved": sorted(s for s, r in rs.items() if r["termination"] == "SUCCESS"),
            "goal_ratio_mean": statistics.mean(r["goal_ratio"] for r in rs.values()),
            "cbs_ms_median": statistics.median([r["cbs_latency_ms_total"] or 0 for r in rs.values()]),
            "mksp": {s: r["makespan_success_only"] for s, r in rs.items() if r["termination"] == "SUCCESS"},
        }
    alive = [c for c in table if table[c]["collisions"] == 0]
    steps = [f"0. disqualified for collisions: {[c for c in table if c not in alive]}"]
    best = max(len(table[c]["solved"]) for c in alive)
    alive = [c for c in alive if len(table[c]["solved"]) == best]
    steps.append(f"1. max instances solved = {best}: {alive}")
    if len(alive) > 1:
        g = max(table[c]["goal_ratio_mean"] for c in alive)
        alive = [c for c in alive if abs(table[c]["goal_ratio_mean"] - g) < 1e-12]
        steps.append(f"2. max mean goal ratio = {g:.4f}: {alive}")
    if len(alive) > 1:
        common = set.intersection(*(set(table[c]["solved"]) for c in alive))
        m = {c: statistics.median([table[c]["mksp"][s] for s in common]) if common else 0 for c in alive}
        lo = min(m.values())
        alive = [c for c in alive if m[c] == lo]
        steps.append(f"3. min median makespan on {len(common)} commonly solved = {lo}: {alive}")
    if len(alive) > 1:
        lo = min(table[c]["cbs_ms_median"] for c in alive)
        alive = [c for c in alive if table[c]["cbs_ms_median"] == lo]
        steps.append(f"4. min median cumulative CBS ms = {lo:.1f}: {alive}")
    chosen = sorted(alive)[0]
    steps.append(f"5. selected {chosen} ({table[chosen]['variant']})")
    res = {"instances": insts, "table": table, "steps": steps, "selected": chosen,
           "selected_variant": table[chosen]["variant"]}
    Path(a.out).write_text(json.dumps(res, indent=1), encoding="utf-8")
    print("\n".join(steps))
    for c, t in table.items():
        print(c, t["variant"], "solved", len(t["solved"]), "goal", round(t["goal_ratio_mean"], 3),
              "cbs_med", round(t["cbs_ms_median"]), "col", t["collisions"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
