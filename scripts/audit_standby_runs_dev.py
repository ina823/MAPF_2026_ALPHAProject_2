"""READ-ONLY audit: which finished runs overlap a system standby (sleep) interval
or contain a solver attempt that exceeded its own limit by more than 1 s?

Wall-clock limits (CBS timeouts, budgets) are meaningless while the machine is
suspended, so such runs are flagged INVALID_STANDBY / ATTEMPT_OVERRUN. Nothing
is deleted or edited; the audit only lists them.

    python -m scripts.audit_standby_runs_dev --standby <intervals.json> --out <json> <batch_dir> [...]
intervals.json: [["2026-12-08T02:39:40", "2026-12-08T03:00:29"], ...] (local time)
"""

from __future__ import annotations

import argparse
import json
from datetime import datetime, timedelta
from pathlib import Path


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("batches", nargs="+")
    ap.add_argument("--standby", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    iv = [(datetime.fromisoformat(s), datetime.fromisoformat(e))
          for s, e in json.loads(Path(a.standby).read_text(encoding="utf-8"))]
    out = []
    for b in a.batches:
        rows = json.loads((Path(b) / "runs.json").read_text(encoding="utf-8"))
        for r in rows:
            if not r.get("run_id"):
                continue
            start = datetime.strptime(r["run_id"][:15], "%Y%m%d_%H%M%S")
            end = start + timedelta(milliseconds=float(r.get("episode_wall_ms") or 0)) + timedelta(seconds=2)
            hit = [(s.isoformat(), e.isoformat()) for s, e in iv if s < end and e > start]
            over = []
            for p in Path(b).glob(f"runs/*/{r['run_id']}/result.json"):
                d = json.loads(p.read_text(encoding="utf-8"))
                for c in d.get("planner_calls", []):
                    lim = c.get("timeout_ms") or (c.get("timeout_sec") or 0) * 1000
                    if lim and (c.get("latency_ms") or 0) > lim + 1000:
                        over.append([c.get("level"), round(c["latency_ms"]), lim])
            flag = "INVALID_STANDBY" if hit else ("ATTEMPT_OVERRUN" if over else "OK")
            out.append({"batch": Path(b).name, "run_id": r["run_id"], "scenario": r["scenario"], "variant": r["variant"],
                        "repeat": r.get("repeat"), "termination": r["termination"], "flag": flag,
                        "standby_overlap": hit, "overruns": over})
    Path(a.out).write_text(json.dumps(out, indent=1), encoding="utf-8")
    bad = [x for x in out if x["flag"] != "OK"]
    by = {}
    for x in out:
        by.setdefault(x["batch"], [0, 0])
        by[x["batch"]][0] += 1
        by[x["batch"]][1] += x["flag"] != "OK"
    for k, (n, m) in by.items():
        print(f"{k:32s} runs={n:4d} flagged={m}")
    for x in bad:
        print(x["flag"], x["batch"], x["scenario"], x["variant"], x["repeat"], x["termination"], x["standby_overlap"][:1], x["overruns"][:1])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
