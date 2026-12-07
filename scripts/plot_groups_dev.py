"""Poster figures for the group-policy round (measured values only). Needs matplotlib.

    python scripts/plot_groups_dev.py <summary_all/runs_summary.json> <out_dir>

fig8   instance-level outcome matrix: condition x method (h_exec 3)
fig9   solver-attempt group size by robot count (aisle width 2)
fig10  h_exec sweep (8 instances: WH8-A, WH16-A, D16W2-1..3, D16W1-1..3)
fig11  16 robots / aisle 2: cumulative CBS time per instance, Global vs packing (same budget)
All DEV (WH64-A STRESS); one run per instance except WH8-A (3 repeats, identical behaviour).
"""

import json
import statistics
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

GLOBAL, UNION, COMP, PACK = "#eb6834", "#1baf7a", "#eda100", "#6250d6"
INK, INK2, GRID, SURF = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False,
                     "figure.facecolor": SURF, "axes.facecolor": SURF, "savefig.facecolor": SURF})
H3_BATCHES = ("G1a_wh8a_r3", "G1b_scale_existing", "G2_multi_n8", "G2_multi_n16", "G2_multi_n32")


def save(fig, out, name):
    for ext in ("png", "svg"):
        fig.savefig(out / f"{name}.{ext}", dpi=300)
    plt.close(fig)


def fig_matrix(rows, out):
    rows = [r for r in rows if r["batch"] in H3_BATCHES]
    conds = [(8, 2), (8, 1), (16, 2), (16, 1), (32, 2), (32, 1), (64, 2)]
    meths = [("IL-only", "IL_ONLY"), ("Pure CBS", "PURE_CBS"), ("Global cap2", "GLOBAL_N2"),
             ("Global PA6+defer", "GLOBAL_PA6_DEFER"), ("Global PA12+defer", "GLOBAL_PA12_DEFER"),
             ("Sel. cap2 (union)", "SEL_N2"), ("Sel. PA6+defer (union)", "SEL_PA6_DEFER"),
             ("Sel. PA12+defer (union)", "SEL_PA12_DEFER"), ("Sel. component PA12", "SEL_COMP_PA12_DEFER"),
             ("Sel. packing PA6", "SEL_PACK_PA6_DEFER"), ("Sel. packing PA12", "SEL_PACK_PA12_DEFER"),
             ("Sel. packing+blocker PA12", "SEL_PACKB_PA12_DEFER")]
    val = np.full((len(conds), len(meths)), np.nan)
    txt = [["" for _ in meths] for _ in conds]
    for i, (n, w) in enumerate(conds):
        for j, (_, v) in enumerate(meths):
            rs = [r for r in rows if r["num_agents"] == n and r.get("aisle_w") == w and r["variant"] == v]
            if not rs:
                continue
            val[i, j] = statistics.mean(r["goal_ratio"] for r in rs)
            s = sum(r["termination"] == "SUCCESS" for r in rs)
            txt[i][j] = f"{s}/{len(rs)}\n{100 * val[i, j]:.0f}%"
    fig, ax = plt.subplots(figsize=(12, 4.4))
    im = ax.imshow(val, cmap="Blues", vmin=0, vmax=1, aspect="auto")
    for i in range(len(conds)):
        for j in range(len(meths)):
            if txt[i][j]:
                ax.text(j, i, txt[i][j], ha="center", va="center", fontsize=7,
                        color="#ffffff" if val[i, j] > 0.6 else INK)
    ax.set_xticks(range(len(meths)))
    ax.set_xticklabels([m for m, _ in meths], rotation=30, ha="right", fontsize=7.5)
    ax.set_yticks(range(len(conds)))
    ax.set_yticklabels([f"{n} robots, aisle {w}" + (" (STRESS)" if n == 64 else "") for n, w in conds])
    for s in ax.spines.values():
        s.set_visible(False)
    cb = fig.colorbar(im, ax=ax, fraction=0.025, pad=0.01)
    cb.set_label("mean robots-at-goal ratio", color=INK2)
    ax.set_title("Instances solved / instances (top) and mean goal ratio (bottom), h_exec=3. DEV; one count per "
                 "instance (WH8-A repeats not counted)", fontsize=9, loc="left", color=INK)
    fig.tight_layout()
    save(fig, out, "fig8_outcome_matrix")


def fig_group_size(rows, out):
    rows = [r for r in rows if r["batch"] in H3_BATCHES and r.get("aisle_w") == 2]
    ns = [8, 16, 32, 64]
    fig, ax = plt.subplots(figsize=(7.2, 3.8))
    for label, v, c, mk in (("Selective, union L0 (PA12+defer)", "SEL_PA12_DEFER", UNION, "o"),
                            ("Selective, Trigger component (PA12)", "SEL_COMP_PA12_DEFER", COMP, "s"),
                            ("Selective, priority packing (PA12)", "SEL_PACK_PA12_DEFER", PACK, "D")):
        ys, xs, mx = [], [], []
        for n in ns:
            rs = [r for r in rows if r["num_agents"] == n and r["variant"] == v and r["group_size_mean"] is not None]
            if rs:
                xs.append(n)
                ys.append(statistics.mean(r["group_size_mean"] for r in rs))
                mx.append(max(r["group_size_max"] for r in rs))
        ax.plot(xs, ys, marker=mk, color=c, linewidth=2, markersize=8, label=label)
        for x, y, m in zip(xs, ys, mx):
            ax.annotate(f"{y:.1f} (max {m})", (x, y), textcoords="offset points", xytext=(6, -3), fontsize=7,
                        color=INK2)
    ax.plot(ns, ns, linestyle=(0, (2, 2)), color=INK2, linewidth=1, label="all robots")
    ax.set_xscale("log", base=2)
    ax.set_yscale("log", base=2)
    ax.set_xticks(ns)
    ax.set_xticklabels([str(n) for n in ns])
    ax.set_yticks([2, 4, 8, 16, 32, 64])
    ax.set_yticklabels(["2", "4", "8", "16", "32", "64"])
    ax.set_xlabel("robots", color=INK2)
    ax.set_ylabel("robots per solver attempt (mean)")
    ax.grid(color=GRID, linewidth=0.8)
    ax.set_title("Re-planned group size per solver attempt, aisle width 2 (DEV; mean over instances, "
                 "failed attempts included)", fontsize=8.5, loc="left", color=INK)
    ax.legend(frameon=False, fontsize=7.5, loc="upper left")
    fig.tight_layout()
    save(fig, out, "fig9_group_size_vs_robots")


def fig_hexec(rows, out):
    inst = {r["scenario"] for r in rows if r["batch"].startswith("G3")}
    hs = [3, 5, 8, 160]
    meths = [("Global PA12+defer", "GLOBAL_PA12_DEFER", GLOBAL), ("Sel. component PA12", "SEL_COMP_PA12_DEFER", COMP),
             ("Sel. packing PA12", "SEL_PACK_PA12_DEFER", PACK)]
    fig, axes = plt.subplots(2, 3, figsize=(11, 5.2), sharex=True)
    for j, (name, v, c) in enumerate(meths):
        succ, cbs, req = [], [], []
        for h in hs:
            rs = [r for r in rows if r["variant"] == v and r["scenario"] in inst and r["h_exec_applied"] == h
                  and (r["batch"].startswith("G3") if h != 3 else r["batch"] in H3_BATCHES)]
            succ.append(sum(r["termination"] == "SUCCESS" for r in rs))
            cbs.append(statistics.median([(r["cbs_ms_median"] or 0) / 1000 for r in rs]))
            req.append(statistics.mean(r["solver_attempts"] for r in rs))
        x = np.arange(len(hs))
        for k, (ax, ys, lab, fmt) in enumerate(((axes[0, j], succ, "instances solved (of 8)", "{:.0f}"),
                                                (axes[1, j], cbs, "cumulative CBS s (median)", "{:.1f}"))):
            ax.bar(x, ys, color=c, width=0.6, edgecolor=SURF)
            for xx, yy in zip(x, ys):
                ax.annotate(fmt.format(yy), (xx, yy), textcoords="offset points", xytext=(0, 2), ha="center",
                            fontsize=7.5, color=INK2)
            ax.set_ylabel(lab if j == 0 else "")
            ax.grid(axis="y", color=GRID, linewidth=0.8)
            ax.set_axisbelow(True)
            if k == 0:
                ax.set_ylim(0, 8.8)
                ax.set_title(f"{name}\nsolver attempts/episode: " + ", ".join(f"{q:.1f}" for q in req),
                             fontsize=8, loc="left", color=INK)
        axes[1, j].set_xticks(x)
        axes[1, j].set_xticklabels(["3", "5", "8", "FULL"])
        axes[1, j].set_xlabel("h_exec", color=INK2)
    fig.suptitle("h_exec sweep on 8 DEV instances (WH8-A, WH16-A, D16W2-1..3, D16W1-1..3; the 3 aisle-1 "
                 "instances fail for every method)", fontsize=9, x=0.01, ha="left", color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    save(fig, out, "fig10_hexec_sweep")


def fig_16w2(rows, out):
    rows = [r for r in rows if r["batch"] in H3_BATCHES and r["num_agents"] == 16 and r.get("aisle_w") == 2]
    names = sorted({r["instance"] for r in rows})
    fig, ax = plt.subplots(figsize=(7.2, 3.6))
    w = 0.38
    for i, (label, v, c) in enumerate((("Global, same budget (PA12+defer)", "GLOBAL_PA12_DEFER", GLOBAL),
                                       ("Selective packing (PA12+defer)", "SEL_PACK_PA12_DEFER", PACK))):
        for k, nm in enumerate(names):
            r = next(x for x in rows if x["instance"] == nm and x["variant"] == v)
            y = (r["cbs_ms_median"] or 0) / 1000
            ax.bar(k - w / 2 + i * w, y, width=w * 0.92, color=c, edgecolor=SURF, label=label if k == 0 else None)
            end = {"SUCCESS": "OK", "SAFE_STOP": "STOP", "TIMEOUT": "T/O"}[r["termination"]]
            ax.annotate(f"{end} {r['agents_at_goal']}/16\n{y:.1f}s", (k - w / 2 + i * w, y), textcoords="offset points",
                        xytext=(0, 2), ha="center", fontsize=7, color=INK2)
    ax.set_xticks(range(len(names)))
    ax.set_xticklabels(names)
    ax.set_ylabel("cumulative CBS time (s)")
    top = max((x["cbs_ms_median"] or 0) / 1000 for x in rows
              if x["variant"] in ("GLOBAL_PA12_DEFER", "SEL_PACK_PA12_DEFER"))
    ax.set_ylim(0, top * 1.2)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    ax.set_title("16 robots, aisle width 2: same recall budget (cap 12, progress guard, deferral, h_exec 3); DEV, 1 run each",
                 fontsize=8.5, loc="left", color=INK)
    ax.legend(frameon=False, fontsize=7.5, ncol=2, loc="upper center", bbox_to_anchor=(0.5, -0.12))
    fig.tight_layout()
    save(fig, out, "fig11_16w2_global_vs_packing")


def main():
    rows = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
    out = Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    for f in (fig_matrix, fig_group_size, fig_hexec, fig_16w2):
        try:
            f(rows, out)
            print("ok", f.__name__)
        except Exception as exc:
            import traceback
            traceback.print_exc()
            print("FAILED", f.__name__, exc)


if __name__ == "__main__":
    main()
