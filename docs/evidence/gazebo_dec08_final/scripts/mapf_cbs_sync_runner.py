#!/usr/bin/env python3
"""MAPF CBS 2-agent Gazebo demo runner (separate Watchdogs must already be READY).

--check is the default: only load and validate existing CBS result.
--run executes the verified route in phases; t=3 is intentionally sequenced
(blue clears shared intersection before green enters). This is a staged,
barrier-synchronized simulation demo, NOT proof of simultaneous t=3 motion
or collision-free physical execution.

Place outside the Git repository, e.g. /workspace/mapf_results/mapf_cbs_sync_runner.py.
"""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path('/workspace/MAPF_2026_ALPHAProject_2')
RESULTS = ROOT / 'outputs/logs/compare_20261207_181829/runs'
CELL_SIZE = 4.0

# Checked, known-safe geometry for this exact map/CBS result.
EXPECTED = [
    {'0': [3, 1], '1': [1, 3]},
    {'0': [3, 2], '1': [2, 3]},
    {'0': [3, 3], '1': [2, 3]},
    {'0': [3, 4], '1': [3, 3]},
    {'0': [3, 5], '1': [4, 3]},
    {'0': [3, 5], '1': [5, 3]},
]
ROBOTS = {'0': 'vehicle_blue', '1': 'vehicle_green'}


def result_path():
    files = sorted(RESULTS.glob('*/result.json'))
    if len(files) != 1:
        raise RuntimeError(f'Expected exactly one CBS result.json in {RESULTS}; found {len(files)}')
    return files[0]


def load_verified_path():
    import json
    p = result_path()
    data = json.loads(p.read_text(encoding='utf-8'))
    if data.get('termination') != 'SUCCESS':
        raise RuntimeError('CBS termination is not SUCCESS')
    trajectory = data.get('trajectory')
    if trajectory != EXPECTED:
        raise RuntimeError('CBS trajectory differs from previously validated intersection plan; refusing execution')
    for a, b in zip(trajectory, trajectory[1:]):
        for key in ROBOTS:
            if sum(abs(x-y) for x,y in zip(a[key],b[key])) > 1:
                raise RuntimeError(f'Non-cardinal step for {key}')
        if a['0'] == a['1'] or b['0'] == b['1']:
            raise RuntimeError('Vertex conflict')
        if a['0'] == b['1'] and a['1'] == b['0']:
            raise RuntimeError('Edge-swap conflict')
    print(f'CBS VERIFIED: {p}', flush=True)
    return trajectory


def local_xy(path, step, key):
    start = path[0][key]
    cell = path[step][key]
    return ((cell[1] - start[1])*CELL_SIZE,
            -(cell[0] - start[0])*CELL_SIZE)


def worker(robot, expected_x, expected_y, target_x, target_y, step):
    # Import existing executor only inside worker (each robot has its own process).
    sys.path.insert(0, str(ROOT))
    import scripts.run_gz_single_robot as s
    from src.ros_bridge.gz_executor_node import GazeboExecutorNode
    from src.ros_bridge.safety_config import make_robot_interface

    def target(row, col, cell_size, x0, y0):
        drift = math.hypot(x0 - expected_x, y0 - expected_y)
        print(f'{robot} t={step}: start=({x0:.3f},{y0:.3f}), '
              f'expected=({expected_x:.3f},{expected_y:.3f}), drift={drift:.3f}m', flush=True)
        if drift > 0.25:
            raise RuntimeError('REFUSED: robot is not at previous CBS waypoint')
        return target_x, target_y

    s.grid_to_world = target
    s.GazeboExecutorNode = lambda: GazeboExecutorNode(
        interface=make_robot_interface(robot),
        node_name=f'mapf_cbs_{robot}_step{step}',
    )
    return s.main()


def launch_phase(path, step, keys):
    children = []
    try:
        for key in keys:
            px, py = local_xy(path, step-1, key)
            tx, ty = local_xy(path, step, key)
            if (px, py) == (tx, ty):
                raise RuntimeError('Unexpected WAIT in active phase')
            cmd = [
                sys.executable, os.path.abspath(__file__), '--worker',
                '--robot', ROBOTS[key], '--step', str(step),
                '--expected-x', str(px), '--expected-y', str(py),
                '--target-x', str(tx), '--target-y', str(ty),
            ]
            print(f'LAUNCH t={step} {ROBOTS[key]}: ({px},{py}) -> ({tx},{ty})', flush=True)
            children.append(subprocess.Popen(cmd, cwd=str(ROOT)))
        pending = set(children)
        while pending:
            for child in list(pending):
                code = child.poll()
                if code is None:
                    continue
                pending.remove(child)
                if code != 0:
                    raise RuntimeError(f'Worker failed (exit={code}); STOP THE RUN and check Watchdog')
            time.sleep(0.1)
        print(f'PHASE PASS t={step} robots={",".join(ROBOTS[k] for k in keys)}', flush=True)
    except BaseException:
        for child in children:
            if child.poll() is None:
                child.terminate()  # Watchdog still enforces 0.5-second command timeout.
        for child in children:
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
        raise


def run(path):
    # Barrier between each phase. t=3 intentionally has two phases:
    # blue exits the shared junction before green enters.
    schedule = [
        (1, ['0', '1']),
        (2, ['0']),          # green WAIT
        (3, ['0']),          # blue clears central junction
        (3, ['1']),          # green enters only after blue stops
        (4, ['0', '1']),
        (5, ['1']),          # blue WAIT
    ]
    print('RUN POLICY: concurrent t=1 and t=4, WAIT t=2/t=5; staged t=3 for clearance.', flush=True)
    print('WARNING: open Gazebo world; physical collision/no-contact not yet independently verified.', flush=True)
    for step, keys in schedule:
        launch_phase(path, step, keys)
    print('CBS SYNC RUN FINISHED: all commanded waypoint motions passed.', flush=True)
    print('NEXT: independently verify both poses, both twists, watchdogs, and collision/contact evidence.', flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true', help='validate CBS route without moving (default)')
    mode.add_argument('--run', action='store_true', help='execute CBS route')
    mode.add_argument('--worker', action='store_true', help=argparse.SUPPRESS)
    ap.add_argument('--robot', choices=list(ROBOTS.values()), help=argparse.SUPPRESS)
    ap.add_argument('--step', type=int, help=argparse.SUPPRESS)
    for name in ('expected-x', 'expected-y', 'target-x', 'target-y'):
        ap.add_argument('--'+name, type=float, help=argparse.SUPPRESS)
    args = ap.parse_args()
    if args.worker:
        if not args.robot or not all(getattr(args, k) is not None for k in
                                     ('step', 'expected_x', 'expected_y', 'target_x', 'target_y')):
            ap.error('worker arguments missing')
        return worker(args.robot, args.expected_x, args.expected_y,
                      args.target_x, args.target_y, args.step)
    path = load_verified_path()
    for step, frame in enumerate(path):
        blue = local_xy(path, step, '0')
        green = local_xy(path, step, '1')
        print(f't={step} blue={frame["0"]} {blue}; green={frame["1"]} {green}')
    if args.run:
        run(path)
    else:
        print('CHECK PASS: No robot command was sent. Use --run for execution.')
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except Exception as exc:
        print(f'ABORT: {exc}', file=sys.stderr, flush=True)
        raise SystemExit(1)
