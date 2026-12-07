"""Poster figures from summarize_recall_policy_dev output (measured values only).

Needs matplotlib (not in the project venv; run with any Python that has it):
    python scripts/plot_recall_policy_dev.py <summary.json> <out_dir>

Every figure states its sample basis: DEV instances, one instance per robot
count; repeats are the same instance (wall-clock spread only).
"""

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

# reference categorical palette (light). Colour follows the METHOD in every figure
# (validated adjacent orders with scripts/validate_palette.js of the dataviz skill).
PURE, GLOBAL, SEL_BASE, SEL_IMP, IL = "#2a78d6", "#eb6834", "#1baf7a", "#6250d6", "#e87ba4"
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"
plt.rcParams.update({"font.size": 10, "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False,
                     "figure.facecolor": "#fcfcfb", "axes.facecolor": "#fcfcfb", "savefig.facecolor": "#fcfcfb"})


def load(p):
    return json.loads(Path(p).read_text(encoding="utf-8"))


def pick(rows, batch, scenario, variant):
    for r in rows:
        if r["batch"] == batch and r["scenario"] == scenario and r["variant"] == variant:
            return r
    return None


def bars(ax, groups, series, value, label=None, err=None, ymax=None, skip_zero_labels=False):
    n = len(series)
    w = 0.8 / n
    for i, (name, color, getter) in enumerate(series):
        xs, ys, lo, hi = [], [], [], []
        for gi, g in enumerate(groups):
            r = getter(g)
            if r is None:
                continue
            v = value(r)
            xs.append(gi - 0.4 + w * (i + 0.5))
            ys.append(0 if v is None else v)
            if err:
                a, b = err(r)
                lo.append(0 if a is None else (ys[-1] - a))
                hi.append(0 if b is None else (b - ys[-1]))
            if label and (ys[-1] > 0 or not skip_zero_labels):
                ax.annotate(label(r), (xs[-1], ys[-1]), textcoords="offset points", xytext=(0, 3),
                            ha="center", va="bottom", fontsize=7.5, color=INK2)
        ax.bar(xs, ys, width=w * 0.92, color=color, label=name, edgecolor="#fcfcfb", linewidth=1,
               yerr=[lo, hi] if err else None, error_kw={"ecolor": INK2, "elinewidth": 1, "capsize": 2})
    ax.set_xticks(range(len(groups)))
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    if ymax:
        ax.set_ylim(0, ymax)


def short(r):
    t = {"SUCCESS": "OK", "SAFE_STOP": "STOP", "TIMEOUT": "T/O"}.get(r["termination"], r["termination"])
    return t


def fig_limit(rows, out):
    b = "F1_n8_recall_sweep"
    sc = "scenario_wh8a_9x8.json"
    caps = [2, 3, 4, 6, 8]
    fig, ax = plt.subplots(figsize=(7.2, 4.0))
    bars(ax, caps, [
        ("Global Hybrid, fixed cap", GLOBAL, lambda n: pick(rows, b, sc, f"GLOBAL_N{n}")),
        ("Selective, fixed cap", SEL_BASE, lambda n: pick(rows, b, sc, f"SEL_N{n}")),
        ("Selective, fixed cap + cooldown deferral", SEL_IMP, lambda n: pick(rows, b, sc, f"SEL_N{n}_DEFER")),
    ], value=lambda r: r["agents_at_goal"], label=short, ymax=9.5)
    ax.set_xticklabels([f"N = {n}" for n in caps])
    ax.set_xlabel("episode CBS call cap max_cbs_calls (first call included)", color=INK2)
    ax.set_ylabel("robots at goal (of 8)")
    ax.set_title("8-robot WH8-A: CBS call cap vs. goal reach  (DEV, 1 instance; OK=SUCCESS, STOP=SAFE_STOP)",
                 fontsize=9.5, color=INK, loc="left")
    ax.legend(frameon=False, fontsize=8, ncol=3, loc="upper center", bbox_to_anchor=(0.5, -0.24))
    fig.tight_layout()
    for ext in ("png", "svg"):
        fig.savefig(out / f"fig1_n8_call_cap_sensitivity.{ext}", dpi=300)
    plt.close(fig)


def fig_cbs_time(rows, out):
    b = "F2_compare_n2_n4_n8"
    scs = [("scenario_corridor_bay_n2.json", "2 robots"), ("scenario_bottleneck_n4.json", "4 robots"),
           ("scenario_wh8a_9x8.json", "8 robots")]
    fig, ax = plt.subplots(figsize=(7.2, 3.6))
    ser = [("Pure CBS", PURE, "PURE_CBS"), ("Global Hybrid", GLOBAL, "GLOBAL_N2"),
           ("Selective (baseline)", SEL_BASE, "SEL_N2"), ("Selective (improved)", SEL_IMP, "SEL_PA6_DEFER")]
    bars(ax, scs, [(n, c, (lambda v: (lambda g: pick(rows, b, g[0], v)))(v)) for n, c, v in ser],
         value=lambda r: r["cbs_ms_median"] / 1000.0,
         err=lambda r: (r["cbs_ms_min"] / 1000.0, r["cbs_ms_max"] / 1000.0),
         label=lambda r: short(r))
    ax.set_xticklabels([s[1] for s in scs])
    ax.set_ylabel("cumulative CBS time per episode (s)")
    ax.set_title("Cumulative CBS wall time: median of 3 repeats, bar = min-max  (DEV, 1 instance per size)",
                 fontsize=9.5, color=INK, loc="left")
    ax.legend(frameon=False, fontsize=8, loc="upper left")
    fig.tight_layout()
    for ext in ("png", "svg"):
        fig.savefig(out / f"fig2_cbs_time_n2_n4_n8.{ext}", dpi=300)
    plt.close(fig)


def fig_replan_ratio(rows, out):
    cases = [("F2_compare_n2_n4_n8", "scenario_wh8a_9x8.json", "WH8-A\n8 robots"),
             ("F3_scale_n16", "scenario_wh16a.json", "WH16-A\n16 robots"),
             ("F4_scale_n32", "scenario_wh32a.json", "WH32-A\n32 robots"),
             ("F4_scale_n32", "scenario_wh32b.json", "WH32-B\n32 robots")]
    cases = [c for c in cases if pick(rows, c[0], c[1], "SEL_PA6_DEFER")]

    def ratio(r):
        if not r or not r["solver_attempts"]:
            return None
        return 100.0 * r["agents_sum_over_attempts"] / (r["solver_attempts"] * r["num_agents"])
    fig, ax = plt.subplots(figsize=(7.2, 3.6))
    bars(ax, cases, [
        ("Global Hybrid", GLOBAL, lambda c: pick(rows, c[0], c[1], "GLOBAL_N2")),
        ("Selective (improved)", SEL_IMP, lambda c: pick(rows, c[0], c[1], "SEL_PA6_DEFER")),
    ], value=lambda r: ratio(r) or 0,
        label=lambda r: f"{ratio(r):.0f}%\n{r['solver_attempts']} att." if ratio(r) is not None else "no call",
        ymax=125)
    ax.set_xticklabels([c[2] for c in cases])
    ax.set_ylabel("robots per solver attempt (% of all)")
    ax.legend(frameon=False, fontsize=8, ncol=2, loc="upper center", bbox_to_anchor=(0.5, -0.22))
    ax.set_title("Re-planned robots per CBS solver attempt, all attempts incl. failed  (DEV, 1 run each)",
                 fontsize=9.5, color=INK, loc="left")
    fig.tight_layout()
    for ext in ("png", "svg"):
        fig.savefig(out / f"fig3_replan_ratio.{ext}", dpi=300)
    plt.close(fig)


def fig_scale(rows, out):
    cases = [("F2_compare_n2_n4_n8", "scenario_wh8a_9x8.json", "WH8-A\n8"),
             ("F3_scale_n16", "scenario_wh16a.json", "WH16-A\n16"), ("F3_scale_n16", "scenario_wh16b.json", "WH16-B\n16"),
             ("F4_scale_n32", "scenario_wh32a.json", "WH32-A\n32"), ("F4_scale_n32", "scenario_wh32b.json", "WH32-B\n32"),
             ("F5_stress_n64", "scenario_wh64a.json", "WH64-A\n64 (STRESS)")]
    cases = [c for c in cases if pick(rows, c[0], c[1], "IL_ONLY")]
    ser = [("IL-only", IL, "IL_ONLY"), ("Pure CBS", PURE, "PURE_CBS"), ("Global Hybrid", GLOBAL, "GLOBAL_N2"),
           ("Selective (baseline)", SEL_BASE, "SEL_N2"), ("Selective (improved)", SEL_IMP, "SEL_PA6_DEFER")]
    fig, ax = plt.subplots(figsize=(9.6, 4.2))
    bars(ax, cases, [(n, c, (lambda v: (lambda g: pick(rows, g[0], g[1], v)))(v)) for n, c, v in ser],
         value=lambda r: 100.0 * r["goal_ratio"], label=short, ymax=112, skip_zero_labels=True)
    fig.text(0.01, 0.01, "Bars at 0% are not labelled: IL-only = T/O at 160 steps; every CBS-based method = SAFE_STOP "
             "(CBS solver timeout on its first request). End states per run: summary.csv.", fontsize=7.5, color=INK2)
    ax.set_xticklabels([c[2] for c in cases])
    ax.set_ylabel("robots at goal at episode end (%)")
    ax.set_title("Scale pilot: goal reach by method  (DEV / STRESS, 1 instance each, 1 run; OK / STOP / T/O = end state)",
                 fontsize=9.5, color=INK, loc="left")
    ax.legend(frameon=False, fontsize=8, ncol=5, loc="upper center", bbox_to_anchor=(0.5, -0.2))
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    for ext in ("png", "svg"):
        fig.savefig(out / f"fig4_scale_goal_reach.{ext}", dpi=300)
    plt.close(fig)


def main():
    rows = load(sys.argv[1])
    out = Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    for f in (fig_limit, fig_cbs_time, fig_replan_ratio, fig_scale):
        try:
            f(rows, out)
            print("ok", f.__name__)
        except Exception as exc:  # report, keep going
            print("FAILED", f.__name__, type(exc).__name__, exc)


if __name__ == "__main__":
    main()
