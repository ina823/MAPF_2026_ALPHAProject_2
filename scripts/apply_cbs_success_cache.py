"""Apply a tightly scoped, opt-in, success-only identical-request cache for CBS.

Runs from the MAPF repository root. Existing default stays unchanged.
Activate only in DEV by setting CBS_REUSE_SUCCESS=1 before the run.
"""
from __future__ import annotations

import datetime
from pathlib import Path

root = Path(__file__).resolve().parents[1]
target = root / "src" / "hybrid" / "subset_cbs_adapter.py"
if not target.is_file():
    raise SystemExit(f"ERROR: missing expected file: {target}")
original = target.read_text(encoding="utf-8")
if "CBS_REUSE_SUCCESS" in original:
    print("Already patched; no change made")
    raise SystemExit(0)

edits = [
    (
        "        self.calls: List[Dict[str, Any]] = []\n",
        "        self.calls: List[Dict[str, Any]] = []\n"
        "        # DEV-only, off by default. Reuse only earlier FULLY VERIFIED success\n"
        "        # for EXACTLY identical group, goals, outside, and map.\n"
        "        self.reuse_success_cache = os.environ.get(\"CBS_REUSE_SUCCESS\") == \"1\"\n"
        "        self._verified_success_cache: dict[tuple, dict] = {}\n",
    ),
    (
        "        rec.update(group=tuple(sorted(start)), outside=tuple(sorted(out)), solver_timeout_sec=solver_sec)\n\n"
        "        work_dir = self.work_root / f\"{self.call_dir_prefix}{rec['call_index']:02d}\"\n",
        "        rec.update(group=tuple(sorted(start)), outside=tuple(sorted(out)), solver_timeout_sec=solver_sec)\n"
        "        rec[\"cache_enabled\"] = self.reuse_success_cache\n"
        "        rec[\"cache_hit\"] = False\n"
        "        # Never cache errors/timeouts. Hash the complete validated planning input;\n"
        "        # in particular an outside robot moving makes this a NEW request.\n"
        "        cache_key = None\n"
        "        if self.reuse_success_cache:\n"
        "            cache_key = (tuple(sorted(start.items())), tuple(sorted(goal.items())),\n"
        "                         tuple(sorted(out.items())), tuple(base.shape), base.tobytes())\n"
        "            cached = self._verified_success_cache.get(cache_key)\n"
        "            if cached is not None:\n"
        "                why, checked = self._check_success(cached, start, goal, out, base, planning)\n"
        "                if not why:\n"
        "                    rec[\"cache_hit\"] = True\n"
        "                    if (perf_counter() - t0) * 1000.0 > float(timeout_ms):\n"
        "                        return finish(\"timeout\", None, \"CACHE_VALIDATION_EXCEEDED_BUDGET\")\n"
        "                    return finish(\"success\", checked, None)\n"
        "                # Fail closed: invalidate any malformed/stale cached result.\n"
        "                del self._verified_success_cache[cache_key]\n\n"
        "        work_dir = self.work_root / f\"{self.call_dir_prefix}{rec['call_index']:02d}\"\n",
    ),
    (
        '        if why:\n            return finish("invalid_path", None, f"{REJECTED}:{why}", inner)\n'
        '        return finish("success", paths, None, inner)\n',
        '        if why:\n            return finish("invalid_path", None, f"{REJECTED}:{why}", inner)\n'
        '        if cache_key is not None:\n'
        '            self._verified_success_cache[cache_key] = {a: list(p) for a, p in paths.items()}\n'
        '        return finish("success", paths, None, inner)\n',
    ),
]
changed = original
for i, (before, after) in enumerate(edits, 1):
    occurrences = changed.count(before)
    if occurrences != 1:
        raise SystemExit(f"ERROR: expected insertion point {i} exactly once, found {occurrences}. "
                         "File has NOT been modified.")
    changed = changed.replace(before, after, 1)
if changed == original:
    raise SystemExit("ERROR: no changes")
# Backup is deliberately outside tracked source; never overwrite an existing backup.
outdir = root / "outputs" / "cbs_cache_backups"
outdir.mkdir(parents=True, exist_ok=True)
stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
backup = outdir / f"subset_cbs_adapter_{stamp}.py"
with backup.open("x", encoding="utf-8") as f:
    f.write(original)
target.write_text(changed, encoding="utf-8")
print("PATCHED:", target.relative_to(root))
print("BACKUP:", backup.relative_to(root))
print("DEFAULT: disabled; to opt in set CBS_REUSE_SUCCESS=1")
