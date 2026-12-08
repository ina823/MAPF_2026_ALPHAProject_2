"""Guarded, strictly sequential experiment driver (DEV / Validation / Test tooling).

Each *unit* is one ``scripts.run_recall_policy_dev`` invocation (typically one
instance with all methods) run in a given working directory (a worktree at the
commit the unit must use). Guarantees:

  * sequential: one unit at a time, nothing in parallel;
  * checkpoint: a unit whose out-dir already has runs.json is skipped; a unit is
    never re-run over existing files (the runner itself refuses an existing dir);
  * pre-check before every unit: free physical / virtual memory thresholds and the
    working tree's tracked files clean (``git status --porcelain --untracked-files=no``);
  * watchdog every 5 s while a unit runs:
      - memory below the abort thresholds           -> ENV_INVALID_MEMORY
      - wall-clock gap > 60 s between two 5 s ticks  -> ENV_INVALID_SUSPEND (the machine slept)
    on either, the unit's process tree is killed, its out-dir is RENAMED (kept,
    never deleted) to ``<out>__ENV_INVALID_<why>_<n>`` and the driver stops;
  * post-check: any run whose CBS attempt returned ``solver_error`` marks the unit
    ENV_SUSPECT_SOLVER_ERROR (environment, not an algorithm failure) and stops;
  * a status file (units_status.json) and an append-only monitor log record
    every decision with timestamps and memory readings.

    python scripts/run_guarded_units_dev.py <plan.json>
plan.json: {"python": ..., "status": <path>, "monitor_log": <path>,
            "min_free_mb": 1200, "min_free_virtual_mb": 2500,
            "abort_free_mb": 500, "abort_free_virtual_mb": 1000,
            "units": [{"name": ..., "cwd": ..., "out_dir": ..., "args": [...]}, ...]}
"""

import ctypes
import json
import os
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path


class MEMORYSTATUSEX(ctypes.Structure):
    _fields_ = [("dwLength", ctypes.c_ulong), ("dwMemoryLoad", ctypes.c_ulong),
                ("ullTotalPhys", ctypes.c_ulonglong), ("ullAvailPhys", ctypes.c_ulonglong),
                ("ullTotalPageFile", ctypes.c_ulonglong), ("ullAvailPageFile", ctypes.c_ulonglong),
                ("ullTotalVirtual", ctypes.c_ulonglong), ("ullAvailVirtual", ctypes.c_ulonglong),
                ("ullAvailExtendedVirtual", ctypes.c_ulonglong)]


def mem():
    s = MEMORYSTATUSEX()
    s.dwLength = ctypes.sizeof(MEMORYSTATUSEX)
    ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(s))
    return int(s.ullAvailPhys / 2 ** 20), int(s.ullAvailPageFile / 2 ** 20)   # free phys MB, free commit MB


def now():
    return datetime.now().isoformat(timespec="seconds")


def kill_tree(pid):
    subprocess.run(["taskkill", "/PID", str(pid), "/T", "/F"], capture_output=True)


def main():
    plan = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
    status_path, log_path = Path(plan["status"]), Path(plan["monitor_log"])
    status = json.loads(status_path.read_text(encoding="utf-8")) if status_path.exists() else {"units": {}}

    def log(msg):
        with log_path.open("a", encoding="utf-8") as fh:
            fh.write(f"{now()} {msg}\n")

    def save():
        status_path.write_text(json.dumps(status, indent=1), encoding="utf-8")

    env = dict(os.environ, PYTHONHASHSEED="0")
    for u in plan["units"]:
        name, out = u["name"], Path(u["out_dir"])
        if (out / "runs.json").exists():
            log(f"SKIP {name} (checkpoint: runs.json exists)")
            continue
        if out.exists():
            log(f"STOP {name}: out-dir exists without runs.json (left for inspection)")
            status["units"][name] = {"status": "STOPPED_EXISTING_PARTIAL", "at": now()}
            save()
            return 3
        # pre-checks
        free, freev = mem()
        dirty = subprocess.run(["git", "status", "--porcelain", "--untracked-files=no"], cwd=u["cwd"],
                               capture_output=True, text=True).stdout.strip()
        head = subprocess.run(["git", "rev-parse", "HEAD"], cwd=u["cwd"], capture_output=True, text=True).stdout.strip()
        if free < plan["min_free_mb"] or freev < plan["min_free_virtual_mb"] or dirty:
            why = f"PRECHECK free={free}MB freev={freev}MB dirty={bool(dirty)}"
            log(f"STOP {name}: {why}")
            status["units"][name] = {"status": "STOPPED_PRECHECK", "why": why, "at": now()}
            save()
            return 2
        out.parent.mkdir(parents=True, exist_ok=True)
        log(f"START {name} head={head[:8]} free={free}MB freev={freev}MB")
        t0 = time.time()
        p = subprocess.Popen([plan["python"], "-m", "scripts.run_recall_policy_dev", *u["args"], "--out-dir", str(out)],
                             cwd=u["cwd"], env=env, stdout=open(str(out) + ".stdout.log", "w", encoding="utf-8"),
                             stderr=subprocess.STDOUT)
        last, min_free, min_freev, why = time.time(), free, freev, None
        while p.poll() is None:
            time.sleep(5)
            t = time.time()
            free, freev = mem()
            min_free, min_freev = min(min_free, free), min(min_freev, freev)
            if t - last > 60:
                why = f"SUSPEND gap={t - last:.0f}s"
            elif free < plan["abort_free_mb"] or freev < plan["abort_free_virtual_mb"]:
                why = f"MEMORY free={free}MB freev={freev}MB"
            last = t
            if why:
                kill_tree(p.pid)
                p.wait()
                break
        rec = {"head": head, "started": datetime.fromtimestamp(t0).isoformat(timespec="seconds"), "ended": now(),
               "wall_s": round(time.time() - t0, 1), "min_free_mb": min_free, "min_free_virtual_mb": min_freev,
               "returncode": p.returncode}
        if why:
            kind = why.split()[0]
            n = 1
            while Path(f"{out}__ENV_INVALID_{kind}_{n}").exists():
                n += 1
            dest = Path(f"{out}__ENV_INVALID_{kind}_{n}")
            if out.exists():
                out.rename(dest)
            rec.update(status=f"ENV_INVALID_{kind}", why=why, kept_as=str(dest))
            status["units"][name] = rec
            save()
            log(f"ABORT {name}: {why}; kept as {dest}")
            return 4
        # post-check: solver_error = environment suspect, never counted as algorithm failure
        bad = []
        for rj in out.glob("runs/*/*/result.json"):
            d = json.loads(rj.read_text(encoding="utf-8"))
            if any(c.get("status") == "solver_error" for c in d.get("planner_calls", [])):
                bad.append(rj.parent.name)
        if p.returncode != 0 or not (out / "runs.json").exists() or bad:
            rec.update(status="ENV_SUSPECT_SOLVER_ERROR" if bad else "RUNNER_FAILED", solver_error_runs=bad)
            status["units"][name] = rec
            save()
            log(f"STOP {name}: {rec['status']} {bad[:3]}")
            return 5
        rec["status"] = "OK"
        status["units"][name] = rec
        save()
        log(f"DONE {name} wall={rec['wall_s']}s min_free={min_free}MB min_freev={min_freev}MB")
    log("ALL_UNITS_DONE")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
