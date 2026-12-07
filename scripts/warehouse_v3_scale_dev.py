"""DEV scale pilot: generate the pre-registered 16/32/64-agent warehouse instances
(scenarios/warehouse_v3_scale_dev/prereg_scale_v0.json) and run static checks.

Runs no CBS and no IL episode. Files are created exclusively (never overwritten);
an existing file must be byte-identical to a same-seed regeneration.
Writes <out>/static_report.json (layout, density, width-1 cells, BFS reachability,
IL input check + OOD class against registry/il_input_reference_v1.json).

    python -m scripts.warehouse_v3_scale_dev --out outputs/scale_dev/static
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from scripts.check_pilot_v2_candidates import agent_metrics, width1_cells  # noqa: E402
from src.common.scenario_loader import load_map_generator_scenario  # noqa: E402
from src.data import generator_v3 as g3  # noqa: E402
from src.data.fingerprint import grid_rows, normalize_grid, sha256_file  # noqa: E402
from src.data.il_compat import check_instance, load_reference  # noqa: E402
from src.data.quality_gate import classify_ood  # noqa: E402
from src.data.registry import create_files_exclusive  # noqa: E402

DEV_DIR = PROJECT_ROOT / "scenarios" / "warehouse_v3_scale_dev"
PREREG = DEV_DIR / "prereg_scale_v0.json"
PREREG_SHA256 = "5da9cbc8400d6acd5fb2c808c8a6d377dabd182872c5e0e27425a21fc48870af"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", required=True)
    ap.add_argument("--prereg", default=None, help="another pre-registration file (its sha256 must be pinned)")
    ap.add_argument("--prereg-sha256", default=None)
    a = ap.parse_args(argv)
    global PREREG, PREREG_SHA256, DEV_DIR
    if a.prereg is not None:
        if not a.prereg_sha256:
            print("REFUSED: --prereg needs --prereg-sha256 (pinned before generation)", file=sys.stderr)
            return 2
        PREREG = (PROJECT_ROOT / a.prereg).resolve()
        PREREG_SHA256 = a.prereg_sha256
        DEV_DIR = PREREG.parent
    raw = PREREG.read_bytes()
    if hashlib.sha256(raw).hexdigest() != PREREG_SHA256:
        print("REFUSED: pre-registration changed after pinning", file=sys.stderr)
        return 2
    prereg = json.loads(raw)
    code_sha = sha256_file(PROJECT_ROOT / "src" / "data" / "generator_v3.py")
    base_sha = sha256_file(PROJECT_ROOT / "src" / "data" / "generator.py")
    reference = load_reference(PROJECT_ROOT / "registry" / "il_input_reference_v1.json")
    report = {"prereg": str(PREREG.relative_to(PROJECT_ROOT)), "prereg_sha256": PREREG_SHA256,
              "generator_v3_sha256": code_sha, "candidates": []}
    for c in prereg["candidates"]:
        rec = {"candidate_id": c["candidate_id"], "slug": c["slug"], "seed": c["seed"], "tier": c.get("tier", "DEV"),
               "params": c["params"], "error": None}
        report["candidates"].append(rec)
        try:
            def once():
                inst = g3.build("warehouse_aisles", c["params"], c["seed"])
                return inst, g3.scenario_files(inst, c["slug"], code_sha256=code_sha, base_generator_sha256=base_sha,
                                               prereg_sha256=PREREG_SHA256, candidate_id=c["candidate_id"])
            inst, (npy, js) = once()
            _, again = once()
            rec["seed_reproducible"] = again == (npy, js)
            mp, sp = DEV_DIR / f"map_{c['slug']}.npy", DEV_DIR / f"scenario_{c['slug']}.json"
            if mp.exists() or sp.exists():
                rec["already_present"] = mp.read_bytes() == npy and sp.read_bytes() == js
                if not rec["already_present"]:
                    raise RuntimeError("existing files differ from regeneration; not overwritten")
            else:
                create_files_exclusive([(mp, npy), (sp, js)])
            rec["scenario"] = str(sp.relative_to(PROJECT_ROOT)).replace("\\", "/")
            rec["scenario_sha256"] = hashlib.sha256(js).hexdigest()
            rec["map_sha256"] = hashlib.sha256(npy).hexdigest()
            grid, starts, goals = load_map_generator_scenario(sp)
            grid = np.asarray(grid)
            free = int((grid == 0).sum())
            rec.update(grid_shape=[int(v) for v in grid.shape], grid_rows=grid_rows(normalize_grid(grid)),
                       free_cells=free, wall_cells=int((grid == 1).sum()),
                       obstacle_ratio=round(int((grid == 1).sum()) / grid.size, 4),
                       num_agents=len(starts), density=round(len(starts) / free, 4),
                       zone_rows=inst.descriptor["zone_rows"], agent_order=inst.descriptor["agent_order"])
            m = agent_metrics(grid, starts, goals)
            rec["agent_metrics"] = m
            rec["width1_cells"] = len(width1_cells(grid))
            il = check_instance(grid, starts, goals, reference)
            ood = classify_ood(il, reference)
            rec["il_warnings"] = len(il["warnings"])
            rec["il_warning_features"] = sorted({w["feature"] for w in il["warnings"]})
            rec["ood"] = ood
        except Exception as exc:  # recorded, candidate kept
            rec["error"] = f"{type(exc).__name__}: {exc}"
        print(c["candidate_id"], rec.get("grid_shape"), "agents", rec.get("num_agents"), "density", rec.get("density"),
              "ood", (rec.get("ood") or {}).get("ood_class"), "features", rec.get("il_warning_features"),
              "err", rec["error"])
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=False)
    (out / "static_report.json").write_text(json.dumps(report, indent=1, default=str), encoding="utf-8")
    return 0 if all(r["error"] is None for r in report["candidates"]) else 1


if __name__ == "__main__":
    sys.exit(main())
