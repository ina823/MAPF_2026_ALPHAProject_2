"""Final poster figures: held-out Test (and Validation) results, measured values only.
Needs matplotlib.  python scripts/plot_final_dev.py <dec08c_dir> <out_dir>

fig12  held-out Test: instances solved per condition, 5 key methods
fig13  algorithm development stages: instances solved on Validation (18) and Test (30)
fig14  held-out Test: re-planned robots per solver attempt and outside-WAIT cost (frozen policy vs Global)
"""

import json
import statistics
import sys
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

PURE, GLOBAL, RECALL, COMP, FINAL, NEUTRAL = "#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#6250d6", "#b5b3ad"
INK, INK2, GRID, SURF = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False,
                     "figure.facecolor": SURF, "axes.facecolor": SURF, "savefig.facecolor": SURF})
CONDS = [(8, 2), (8, 1), (16, 2), (16, 1), (32, 2), (32, 1)]


def save(fig, out, name):
    for ext in ("png", "svg"):
        fig.savefig(out / f"{name}.{ext}", dpi=300)
    plt.close(fig)


def load(p):
    return json.loads(Path(p).read_text(encoding="utf-8"))


def fig_test_conditions(runs, out):
    meths = [("Pure CBS", "PURE_CBS", PURE), ("Global Hybrid (same budget)", "GLOBAL_PA48_DEFER", GLOBAL),
             ("Selective, recall-improved", "SEL_PA6_DEFER", RECALL), ("Selective, component packing", "SEL_PACK_PA12_DEFER", COMP),
             ("Selective, adaptive (frozen)", "SEL_PACK_N48_G4_SF_ER", FINAL)]
    fig, ax = plt.subplots(figsize=(10, 4))
    w = 0.16
    for i, (lab, v, c) in enumerate(meths):
        xs, ys = [], []
        for k, (n, aw) in enumerate(CONDS):
            rs = [r for r in runs if r["variant"] == v and r["num_agents"] == n and r.get("aisle_w") == aw]
            xs.append(k - 0.4 + w * (i + 0.5))
            ys.append(sum(r["termination"] == "SUCCESS" for r in rs))
        ax.bar(xs, ys, width=w * 0.92, color=c, label=lab, edgecolor=SURF)
        for x, y in zip(xs, ys):
            ax.annotate(str(y), (x, y), textcoords="offset points", xytext=(0, 2), ha="center", fontsize=7.5, color=INK2)
    ax.set_xticks(range(len(CONDS)))
    ax.set_xticklabels([f"{n} robots\naisle width {aw}" for n, aw in CONDS])
    ax.set_ylabel("instances solved (of 5)")
    ax.set_ylim(0, 5.8)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    ax.set_title("Held-out Test (30 instances, run once after the policy freeze): all robots at goal, per condition",
                 fontsize=9, loc="left", color=INK)
    ax.legend(frameon=False, fontsize=7.5, ncol=5, loc="upper center", bbox_to_anchor=(0.5, -0.2))
    fig.tight_layout()
    save(fig, out, "fig12_test_success_by_condition")


def fig_stages(val_runs, test_runs, out):
    stages = [("IL-only", "IL_ONLY"), ("Safety-only", "SAFETY_ONLY"), ("Pure CBS", "PURE_CBS"),
              ("Global Hybrid\n(existing)", "GLOBAL_N2"), ("Selective\n(existing)", "SEL_N2"),
              ("Selective\nrecall-improved", "SEL_PA6_DEFER"), ("Selective\ncomponent packing", "SEL_PACK_PA12_DEFER"),
              ("Selective\nadaptive (frozen)", "SEL_PACK_N48_G4_SF_ER")]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.4), sharey=False)
    for ax, runs, n, title in ((axes[0], val_runs, 18, "Validation (18 instances, selection set)"),
                               (axes[1], test_runs, 30, "held-out Test (30 instances)")):
        ys = [sum(1 for r in runs if r["variant"] == v and r["termination"] == "SUCCESS") for _, v in stages]
        cols = [FINAL if v == "SEL_PACK_N48_G4_SF_ER" else NEUTRAL for _, v in stages]
        ax.bar(range(len(stages)), ys, color=cols, edgecolor=SURF)
        for x, y in enumerate(ys):
            ax.annotate(f"{y}/{n}", (x, y), textcoords="offset points", xytext=(0, 2), ha="center", fontsize=7.5, color=INK2)
        ax.set_xticks(range(len(stages)))
        ax.set_xticklabels([s.replace("\n", " ") for s, _ in stages], fontsize=7, rotation=35, ha="right")
        ax.set_ylim(0, n * 1.12)
        ax.set_ylabel("instances solved")
        ax.grid(axis="y", color=GRID, linewidth=0.8)
        ax.set_axisbelow(True)
        ax.set_title(title, fontsize=9, loc="left", color=INK)
    fig.suptitle("Development stages (8 / 16 / 32 robots, aisle width 1 and 2; one run per instance; Global with the "
                 "frozen budget: Validation 6/18, Test 9/30)", fontsize=8.5, x=0.01, ha="left", color=INK2)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    save(fig, out, "fig13_development_stages_val_test")


def fig_cost(runs, out):
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.6))
    for (lab, v, c) in (("Global Hybrid (same budget)", "GLOBAL_PA48_DEFER", GLOBAL),
                        ("Selective, adaptive (frozen)", "SEL_PACK_N48_G4_SF_ER", FINAL)):
        gs, ws = [], []
        for n in (8, 16, 32):
            rs = [r for r in runs if r["variant"] == v and r["num_agents"] == n]
            g = [r["group_size_mean"] for r in rs if r["group_size_mean"] is not None]
            gs.append(statistics.mean(g) if g else 0)
            ws.append(statistics.mean(r["outside_wait_agent_steps"] for r in rs))
        for ax, ys, fmt in ((axes[0], gs, "{:.1f}"), (axes[1], ws, "{:.0f}")):
            ax.plot([8, 16, 32], ys, marker="o" if c == FINAL else "s", color=c, linewidth=2, markersize=7, label=lab)
            for x, y in zip([8, 16, 32], ys):
                ax.annotate(fmt.format(y), (x, y), textcoords="offset points", xytext=(5, 4), fontsize=7.5, color=INK2)
    axes[0].set_ylabel("robots per solver attempt (mean)")
    axes[1].set_ylabel("outside-robot WAIT (robot-steps / episode, mean)")
    for ax in axes:
        ax.set_xticks([8, 16, 32])
        ax.set_xlabel("robots", color=INK2)
        ax.grid(color=GRID, linewidth=0.8)
        ax.legend(frameon=False, fontsize=7.5, loc="upper left")
    axes[0].set_title("Re-planned group size (held-out Test, all runs; includes full-robot\nG fallback attempts, e.g. on aisle-1 instances)", fontsize=8.5, loc="left", color=INK)
    axes[1].set_title("Cost of holding non-group robots (held-out Test)", fontsize=9, loc="left", color=INK)
    fig.tight_layout()
    save(fig, out, "fig14_test_group_size_and_wait_cost")


def main():
    d, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    test = load(d / "summary_TEST/runs_summary.json")
    val = load(d / "summary_VAL/runs_summary.json")
    for f, args in ((fig_test_conditions, (test,)), (fig_stages, (val, test)), (fig_cost, (test,))):
        try:
            f(*args, out)
            print("ok", f.__name__)
        except Exception as exc:
            import traceback
            traceback.print_exc()
            print("FAILED", f.__name__, exc)


if __name__ == "__main__":
    main()
