"""Extra poster figures from finished logs (measured values only). Needs matplotlib.

    python scripts/plot_poster_extra_dev.py <final_dir> <out_dir>

fig5  8-robot WH8-A event panels: baseline Selective vs improved Selective
fig6  robots at goal over time: WH8-A (Global / Sel baseline / Sel improved)
      and WH16-A (same three + matched-budget Global)
fig7  first-trigger WFG composition: largest WFG group vs L0 union vs all robots
"""

import glob
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

GLOBAL, SEL_BASE, SEL_IMP = "#eb6834", "#1baf7a", "#6250d6"
INK, INK2, GRID, WALL, OTHER, SURF = "#0b0b0b", "#52514e", "#e4e3df", "#3d3c3a", "#c9c8c3", "#fcfcfb"
plt.rcParams.update({"font.size": 10, "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False,
                     "figure.facecolor": SURF, "axes.facecolor": SURF, "savefig.facecolor": SURF})
DPI = 300


def result(final, batch, variant, scen):
    for p in glob.glob(f"{final}/{batch}/runs/{variant}/*/result.json"):
        d = json.loads(Path(p).read_text(encoding="utf-8"))
        if Path(d["scenario"]).name == scen:
            return d
    raise FileNotFoundError((batch, variant, scen))


def save(fig, out, name):
    for ext in ("png", "svg"):
        fig.savefig(out / f"{name}.{ext}", dpi=DPI)
    plt.close(fig)


def draw_state(ax, grid, frame, goals, group, title, held=True):
    h, w = grid.shape
    ax.set_xlim(-0.5, w - 0.5)
    ax.set_ylim(h - 0.5, -0.5)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for s in ax.spines.values():
        s.set_visible(False)
    for r in range(h):
        for c in range(w):
            ax.add_patch(Rectangle((c - 0.5, r - 0.5), 1, 1, facecolor=WALL if grid[r, c] else SURF,
                                   edgecolor=GRID, linewidth=0.6))
    for a, g in goals.items():
        ax.add_patch(Rectangle((g[1] - 0.32, g[0] - 0.32), 0.64, 0.64, fill=False, edgecolor=INK2,
                               linewidth=0.8, linestyle=(0, (2, 1.5))))
        ax.text(g[1] + 0.3, g[0] + 0.38, str(a), fontsize=5.5, color=INK2, ha="right", va="bottom")
    for a, p in frame.items():
        at_goal = tuple(p) == tuple(goals[a])
        in_group = a in group
        face = SEL_IMP if in_group else OTHER
        ax.add_patch(Circle((p[1], p[0]), 0.36, facecolor=face, edgecolor=INK if at_goal else SURF,
                            linewidth=1.6 if at_goal else 0.8))
        ax.text(p[1], p[0], str(a), fontsize=7, ha="center", va="center",
                color="#ffffff" if in_group else INK)
    ax.set_title(title, fontsize=8, color=INK, loc="left")


def fig_events(final, out):
    scen = "scenario_wh8a_9x8.json"
    base = result(final, "F2_compare_n2_n4_n8", "SEL_N2", scen)
    imp = result(final, "F2_compare_n2_n4_n8", "SEL_PA6_DEFER", scen)
    grid = np.load(Path("scenarios/warehouse_v3_dev/map_wh8a_9x8.npy"))
    goals = {int(k): tuple(v) for k, v in imp["goals"].items()}
    groups = {}
    for c in imp["planner_calls"]:
        if str(c["request_outcome"]).startswith("EXECUTE") and c["status"] == "success":
            groups[c["request_trigger_t"]] = [int(a) for a in c["group"]]
    trig = {x["t"]: x for x in imp["dev_settings"]["recall_variant"]["triggers"]}

    def fr(d, t):
        return {int(k): tuple(v) for k, v in d["trajectory"][t].items()}

    panels = [
        (base, 4, groups[4], "baseline & improved  t=4\nCBS #1 L0 {1,2,5} (aisle)"),
        (base, 12, groups[12], "t=12  CBS #2 L1 {0,1,3}\n(4,6 meet head-on, top row)"),
        (base, 17, [4, 6], "BASELINE t=17: SAFE_STOP\ncall cap 2 used, {4,6} refused (6/8)"),
        (imp, 17, groups[17], "IMPROVED t=17  CBS #3\nL0 {4,6} (swap); h_exec=3"),
        (imp, 21, [5, 6], f"IMPROVED t=21  6 blocked by\nparked 5: {trig[21]['outcome']}"),
        (imp, 22, groups[22], "IMPROVED t=22  CBS #4\nL0 {5,6} after cooldown"),
        (imp, 25, [], "IMPROVED t=25  SUCCESS 8/8"),
    ]
    fig, axes = plt.subplots(1, len(panels), figsize=(15.5, 3.4))
    for ax, (d, t, g, title) in zip(axes, panels):
        draw_state(ax, grid, fr(d, t), goals, g, title)
    fig.suptitle("WH8-A (DEV, 1 instance): violet = robots in the CBS group of this event, gray = other robots "
                 "(held = WAIT during the 3-step CBS window), dark ring = at goal, dashed square = goal (id)",
                 fontsize=9, color=INK, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    save(fig, out, "fig5_n8_event_panels")


def goal_curve(d):
    g = {k: tuple(v) for k, v in d["goals"].items()}
    return [sum(tuple(fr[k]) == g[k] for k in g) for fr in d["trajectory"]]


def fig_goal_curves(final, out):
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.6))
    specs = [
        (axes[0], "F2_compare_n2_n4_n8", "scenario_wh8a_9x8.json", 8,
         "WH8-A, 8 robots (DEV; identical over 3 repeats)"),
        (axes[1], "F3_scale_n16", "scenario_wh16a.json", 16, "WH16-A, 16 robots (DEV; 1 run)"),
    ]
    for ax, batch, scen, n, name in specs:
        lines = [("Global Hybrid (cap 2)", "GLOBAL_N2", GLOBAL, (0, (4, 2))),
                 ("Selective baseline (cap 2)", "SEL_N2", SEL_BASE, (0, (4, 2))),
                 ("Selective improved", "SEL_PA6_DEFER", SEL_IMP, "solid")]
        if batch == "F3_scale_n16":
            lines.insert(1, ("Global, same budget as improved", "GLOBAL_PA6_DEFER", GLOBAL, "solid"))
        for label, v, color, ls in lines:
            d = result(final, batch, v, scen)
            y = goal_curve(d)
            dashed = ls != "solid"      # baselines drawn wider and below so they stay visible under overlaps
            ax.step(range(len(y)), y, where="post", color=color, linestyle=ls, linewidth=3.6 if dashed else 2.0,
                    label=label, zorder=1 if dashed else 2)
            end = {"SUCCESS": "OK", "SAFE_STOP": "STOP"}.get(d["termination"], d["termination"])
            ax.plot([len(y) - 1], [y[-1]], marker="o", markersize=8, color=color, markeredgecolor=SURF)
            ax.annotate(f"{end} t={len(y) - 1}", (len(y) - 1, y[-1]), textcoords="offset points",
                        xytext=(4, -12 if "Global" in label else 4), fontsize=7.5, color=INK2)
            for c in d["cbs_calls"]:
                tt = c.get("trigger_timestep")
                if tt is not None:
                    ax.plot([tt], [-0.6 if "Selective" in label else -1.2], marker="|", markersize=9, color=color)
        ax.set_xlim(0, 36)
        ax.set_ylim(-1.8, n + 0.8)
        ax.set_xlabel("time step  (ticks below 0 = CBS request times)", color=INK2)
        ax.set_ylabel(f"robots at goal (of {n})")
        ax.set_title(name, fontsize=9, loc="left", color=INK)
        ax.yaxis.get_major_locator().set_params(integer=True)
        ax.grid(axis="y", color=GRID, linewidth=0.8)
        ax.legend(frameon=False, fontsize=7.5, loc="upper left")
    fig.text(0.01, 0.01, "Dashed (wide) baselines coincide with the solid line of the same colour until they stop; "
             "end markers: OK = SUCCESS, STOP = SAFE_STOP.", fontsize=7.5, color=INK2)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    save(fig, out, "fig6_goal_reach_over_time")


def fig_groups(final, out):
    rows = json.loads((Path(final) / "analysis" / "wfg_group_analysis.json").read_text(encoding="utf-8"))
    pick = [("scenario_wh8a_9x8.json", 4, "WH8-A t=4"), ("scenario_wh16a.json", 4, "WH16-A t=4"),
            ("scenario_wh32a.json", 5, "WH32-A t=5"), ("scenario_wh64a.json", 4, "WH64-A t=4"),
            ("scenario_wh16b.json", 2, "WH16-B t=2"), ("scenario_wh32b.json", 2, "WH32-B t=2")]
    data = []
    for scen, t, name in pick:
        r = next(x for x in rows if x["scenario"] == scen and x["t"] == t and x["variant"] == "SEL_PA6_DEFER")
        sent = max((len(a[1]) for a in r["logged_attempts"][:1]), default=0)
        data.append((name, r, sent))
    fig, ax = plt.subplots(figsize=(10, 4))
    x = np.arange(len(data))
    w = 0.26
    ser = [("largest single WFG group", SEL_BASE, lambda r, s: max(r["groups_sizes"])),
           ("L0 = union of all groups", SEL_IMP, lambda r, s: r["L0_size"]),
           ("robots in first solver call", GLOBAL, lambda r, s: s)]
    for i, (label, color, f) in enumerate(ser):
        ys = [f(r, s) for _, r, s in data]
        xs = x - w + i * w
        ax.bar(xs, ys, width=w * 0.92, color=color, label=label, edgecolor=SURF)
        for xx, yy in zip(xs, ys):
            ax.annotate(str(yy), (xx, yy), textcoords="offset points", xytext=(0, 2), ha="center", fontsize=7.5,
                        color=INK2)
    labels = []
    for name, r, s in data:
        why = r["L0_skip"] or "L0 called"
        why = {"EQUALS_ALL_AGENTS": "L0 = all -> G", "GOAL_UNREACHABLE_WITH_OUTSIDE_HELD": "L0 unreachable\n(outside held) -> G"}.get(why, why)
        labels.append(f"{name}\nWFG groups: {r['n_groups']}, n={r['n_agents']}\n{why}")
    ax.set_xticks(x)
    ax.set_xticklabels(labels, fontsize=7.5)
    ax.set_ylabel("robots")
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    ax.set_title("First Selective trigger: independent WFG groups are small; the L0 union and the solver call are not"
                 "  (rebuilt from logs, all match the logged call)", fontsize=8.5, loc="left", color=INK)
    ax.legend(frameon=False, fontsize=8, ncol=3, loc="upper center", bbox_to_anchor=(0.5, -0.32))
    fig.tight_layout()
    save(fig, out, "fig7_first_trigger_group_composition")


def main():
    final, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    for f in (fig_events, fig_goal_curves, fig_groups):
        try:
            f(final, out)
            print("ok", f.__name__)
        except Exception as exc:
            import traceback
            traceback.print_exc()
            print("FAILED", f.__name__, exc)


if __name__ == "__main__":
    main()
