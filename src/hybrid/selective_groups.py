"""Component-based group selection for the Selective planner -- DEV opt-in (rule
``selective-groups-v0``). Pure functions; nothing here calls a solver or moves
a robot. ``SelectivePlanner`` uses them only when ``SelectiveConfig.group_policy``
is not the default ``UNION``.

Definitions (all on the WFG of the Trigger step, rebuilt fresh at every CBS
request -- a group is never reused from an earlier request):

  WFG group     a connected component of the candidate wait-for graph with
                >= 2 agents and >= 1 blocked agent (``wfg.build_wfg``).
  trigger agents the agents the partial Trigger named at this step (the
                Monitor's persistent conflict key). Empty for a FULL_REPEAT.
  trigger component  the union of the WFG groups that contain at least one
                trigger agent. If there is none (FULL_REPEAT, or the key's
                agents are in no WFG group), the trigger component is empty
                and the caller falls back to the priority order.

Priority (deterministic, starvation-aware):
  key(g) = ( -(max no-progress streak in g + skipped(g)),
             -(blocked agents in g),
             min agent id in g )
  ``skipped(g)`` counts earlier requests in which a group with exactly the same
  agent set was present but not chosen; the no-progress streak is not reset by
  a CBS window, so a waiting group's priority keeps rising.

Blocker expansion (opt-in, verified relation only):
  For each group agent, one deterministic static-grid shortest path S_t ->
  goal (robots ignored, BFS distance from the goal, neighbour order
  up/down/left/right). An outside agent standing on such a path cell, or on a
  group goal, is a *path / goal blocker*. Blockers are added and the
  reachability check (outside agents held at S_t, BFS) is repeated, at most
  ``depth`` rounds and never beyond ``max_size``. The expansion is accepted
  only if every group agent's goal is then reachable -- i.e. adding exactly
  those agents removed the verified obstruction. Nearby agents that are on no
  such path are never added.
"""

from __future__ import annotations

from typing import Mapping, Optional, Sequence

import numpy as np

from src.il.nav_hint import bfs_dist

RULE_VERSION = "selective-groups-v0"
GROUP_UNION = "UNION"
GROUP_TRIGGER = "TRIGGER_COMPONENT"
GROUP_PACKING = "PRIORITY_PACKING"
GROUP_POLICIES = (GROUP_UNION, GROUP_TRIGGER, GROUP_PACKING)

Cell = tuple[int, int]
_NEIGH = ((-1, 0), (1, 0), (0, -1), (0, 1))


def trigger_component(groups: Sequence[Sequence[int]], trigger_agents: Sequence[int]) -> tuple[int, ...]:
    tg = {int(a) for a in trigger_agents}
    if not tg:
        return ()
    out: set[int] = set()
    for g in groups:
        if tg & set(g):
            out |= set(g)
    return tuple(sorted(out))


def group_key(group: Sequence[int]) -> tuple[int, ...]:
    return tuple(sorted(int(a) for a in group))


def priority_order(groups: Sequence[Sequence[int]], stall: Mapping[int, int], blocked: Sequence[int],
                   skipped: Mapping[tuple, int]) -> list[tuple[tuple[int, ...], dict]]:
    """[(group, info)] highest priority first. Deterministic."""
    bl = set(int(a) for a in blocked)
    rows = []
    for g in groups:
        g = group_key(g)
        st = max((int(stall.get(a, 0)) for a in g), default=0)
        sk = int(skipped.get(g, 0))
        info = {"max_stall": st, "skipped_before": sk, "blocked_in_group": len(bl & set(g)),
                "score": st + sk}
        rows.append(((-(st + sk), -info["blocked_in_group"], min(g)), g, info))
    rows.sort(key=lambda r: r[0])
    return [(g, info) for _, g, info in rows]


def _static_path(grid: np.ndarray, start: Cell, goal: Cell) -> Optional[list[Cell]]:
    dist = bfs_dist(grid, goal)
    if int(dist[start]) < 0:
        return None
    path, cur = [start], start
    h, w = grid.shape
    while cur != goal:
        d = int(dist[cur])
        for dr, dc in _NEIGH:
            nr, nc = cur[0] + dr, cur[1] + dc
            if 0 <= nr < h and 0 <= nc < w and int(dist[nr, nc]) == d - 1:
                cur = (nr, nc)
                break
        else:  # pragma: no cover - BFS guarantees a predecessor
            return None
        path.append(cur)
    return path


def unreachable_with_outside_held(grid: np.ndarray, group: Sequence[int], s_t: Mapping[int, Cell],
                                  goals: Mapping[int, Cell]) -> tuple[int, ...]:
    """Same rule as SelectivePlanner._level_plans: outside agents are walls."""
    held = np.array(grid, dtype=np.int64, copy=True)
    gs = set(group)
    for a, p in s_t.items():
        if a not in gs:
            held[p] = 1
    return tuple(a for a in sorted(gs) if held[goals[a]] == 1 or int(bfs_dist(held, goals[a])[s_t[a]]) < 0)


def direct_blockers(grid: np.ndarray, group: Sequence[int], s_t: Mapping[int, Cell],
                    goals: Mapping[int, Cell]) -> dict[int, list[str]]:
    """{outside agent: [why]} -- outside agents on a group goal or on the group's
    deterministic static shortest paths."""
    gs = set(group)
    on_cell = {tuple(p): a for a, p in s_t.items() if a not in gs}
    out: dict[int, list[str]] = {}
    for a in sorted(gs):
        g = tuple(goals[a])
        if g in on_cell:
            out.setdefault(on_cell[g], []).append(f"GOAL_OF_{a}")
        path = _static_path(np.asarray(grid), tuple(s_t[a]), g)
        for c in path or ():
            if c in on_cell:
                out.setdefault(on_cell[c], []).append(f"PATH_OF_{a}")
    return out


def expand_with_blockers(grid: np.ndarray, group: Sequence[int], s_t: Mapping[int, Cell],
                         goals: Mapping[int, Cell], *, depth: int, max_size: Optional[int]) -> dict:
    """Iterative verified blocker expansion. Returns a record with the final
    group, the rounds, and ``ok`` (every goal reachable with outside held)."""
    cur = set(group)
    rounds = []
    for _ in range(depth):
        unreach = unreachable_with_outside_held(grid, cur, s_t, goals)
        bl = direct_blockers(grid, cur, s_t, goals)
        if not unreach and not any(w.startswith("GOAL_OF") for ws in bl.values() for w in ws):
            break
        add = sorted(bl)
        if not add:
            break
        if max_size is not None and len(cur) + len(add) > max_size:
            rounds.append({"added": add, "why": {a: bl[a] for a in add}, "refused": "MAX_GROUP_SIZE"})
            break
        cur |= set(add)
        rounds.append({"added": add, "why": {a: bl[a] for a in add}})
    final_unreach = unreachable_with_outside_held(grid, cur, s_t, goals)
    goal_held = [a for a in cur if any(tuple(p) == tuple(goals[a]) for b, p in s_t.items() if b not in cur)]
    return {"group": tuple(sorted(cur)), "rounds": rounds, "unreachable": list(final_unreach),
            "goal_blocked": goal_held, "ok": not final_unreach and not goal_held}
