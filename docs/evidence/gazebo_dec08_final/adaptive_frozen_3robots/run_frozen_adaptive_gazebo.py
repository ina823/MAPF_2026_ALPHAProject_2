#!/usr/bin/env python3
"""One-shot frozen Adaptive Selective 3-robot Gazebo replay. No policy changes."""
import json
import os
import subprocess
import sys
import time
import traceback
from datetime import datetime
from pathlib import Path

ROOT = Path('/workspace/MAPF_2026_ALPHAProject_2')
WORK = Path('/workspace/mapf_results')
CODE = WORK / 'adaptive_code_1cc8e1f'
SOLVER = Path('/workspace/third_party/multi_agent_path_planning/centralized/cbs')
VARIANT = 'SEL_PACK_N48_G4_SF_ER'


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


def main():
    from subprocess import run
    WORK.mkdir(parents=True, exist_ok=True)
    if not CODE.exists():
        print('Preparing frozen runtime worktree at 1cc8e1f', flush=True)
        subprocess.run(['git', 'worktree', 'add', '--detach', str(CODE), '1cc8e1f'],
                       cwd=str(ROOT), check=True)
    actual_commit = subprocess.check_output(['git', '-C', str(CODE), 'rev-parse', 'HEAD'], text=True).strip()
    expected_commit = subprocess.check_output(['git', '-C', str(ROOT), 'rev-parse', '1cc8e1f'], text=True).strip()
    if actual_commit != expected_commit:
        raise RuntimeError('Frozen code worktree is not at 1cc8e1f; refused')
    out = WORK / ('adaptive_gazebo_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
    out.mkdir(parents=True, exist_ok=False)
    state = {'outcome': 'INCOMPLETE',
             'mode': 'frozen Adaptive Selective offline Python -> 3-robot Gazebo staged replay',
             'policy_freeze_commit': '2da2533', 'runtime_commit': '1cc8e1f',
             'variant': VARIANT,
             'scenario_role': 'SUPPLEMENTAL_3_ROBOT_DEMO_NOT_HELDOUT_TEST',
             'real_time_il_cbs': False, 'map_walls_in_gazebo': False,
             'source_repo': str(CODE)}
    processes = []
    watchdogs, wd_files = [], []
    monitor = None
    try:
        if os.environ.get('PYTHONHASHSEED') != '0':
            raise RuntimeError('PYTHONHASHSEED=0 required before Python starts')
        sys.path.insert(0, str(CODE))
        from scripts.run_selective_p3_dev import scenario
        import numpy as np
        grid, starts, goals, _ = scenario('P3F')
        mp = out / 'map.npy'
        np.save(mp, grid)
        sp = out / 'scenario.json'
        save(sp, {
            'scenario_id': 'adaptive_gazebo_P3F_3robots_demo',
            'map_id': 'P3F_development_map',
            'map_file': str(mp),
            'agents': [{'agent_id': i,
                        'start': [int(starts[i][1]), int(starts[i][0])],
                        'goal': [int(goals[i][1]), int(goals[i][0])]}
                       for i in sorted(starts)],
        })
        freeze = json.loads((CODE / 'heldout/validation_v1/policy_freeze_v1.json').read_text())
        if freeze['selected']['variant'] != VARIANT:
            raise RuntimeError('Frozen variant mismatch - refusing run')
        print('1/2 RUN frozen Adaptive on three-robot P3F-derived DEMO scenario', flush=True)
        cmd = [sys.executable, '-m', 'scripts.run_recall_policy_dev',
               '--solver-root', str(SOLVER), '--scenario', str(sp), '--variant', VARIANT,
               '--max-steps', '160', '--repeats', '1', '--data-role', 'DEV',
               '--out-dir', str(out/'python_run')]
        with (out / 'adaptive_generation.log').open('w', encoding='utf-8') as log:
            p = run(cmd, cwd=str(CODE), stdout=log, stderr=subprocess.STDOUT,
                    check=False, env=dict(os.environ, PYTHONHASHSEED='0'))
        if p.returncode:
            raise RuntimeError('Adaptive Python runner error, see adaptive_generation.log')
        results = list((out/'python_run'/'runs'/VARIANT).glob('*/result.json'))
        if len(results) != 1:
            raise RuntimeError('Expected exactly one Adaptive result.json, got '+str(len(results)))
        d = json.loads(results[0].read_text())
        requests = d.get('dev_settings', {}).get('recall_variant', {}).get('selective_requests') or []
        executed = [r for r in requests if str(r.get('outcome', '')).startswith('EXECUTE')]
        partial = [r for r in executed if 0 < len(r.get('executed_group') or []) < 3]
        if d.get('termination') != 'SUCCESS' or not d.get('all_at_goal'):
            raise RuntimeError('Frozen Adaptive did not reach all goals on 3-robot demo: '
                               + str(d.get('termination')))
        if not partial or 'CBS' not in d.get('action_sources', []):
            raise RuntimeError('No accepted partial CBS recovery in Adaptive trace (not a replay demo)')
        route = d['trajectory']
        if not route or len(d.get('action_sources', [])) != len(route)-1:
            raise RuntimeError('Invalid Adaptive trajectory length')
        if any(set(s) != {'0','1','2'} for s in route):
            raise RuntimeError('Trace does not contain robot IDs 0/1/2')
        for a, b in zip(route, route[1:]):
            if len({tuple(p) for p in b.values()}) != 3:
                raise RuntimeError('Vertex collision in Python trace')
            for i in ('0','1','2'):
                if sum(abs(x-y) for x,y in zip(a[i],b[i])) > 1:
                    raise RuntimeError('Illegal non-adjacent grid move')
                for j in ('0','1','2'):
                    if i != j and a[i] == b[j] and a[j] == b[i] and a[i] != b[i]:
                        raise RuntimeError('Edge-swap collision in Python trace')
        adapted = dict(d)
        adapted['selective_records'] = [{**r,
            'outside_held': [i for i in range(3) if i not in (r.get('executed_group') or [])]}
            for r in executed]
        save(out/'adaptive_trace.json', adapted)
        state.update(python_termination=d['termination'], python_all_at_goal=True,
                     python_steps=len(route)-1, partial_groups=[r['executed_group'] for r in partial],
                     adaptive_requests=len(requests), source_result=str(results[0]))

        # Existing verified Gazebo driver reused without modifying policy or older results.
        sys.path.insert(0, str(WORK))
        import mapf_selective_gazebo_video as m
        m.no_existing_gazebo()
        world = m.make_3robot_world(out, route)
        world.rename(out / 'adaptive_3robots_contacts.sdf')
        world = out / 'adaptive_3robots_contacts.sdf'
        print('2/2 Replay frozen Adaptive trace in Gazebo', flush=True)
        gazebo = m.start_process(['gz','sim','-r','-s','--record-path',
                                  str(out/'gazebo_log'), str(world),'--force-version','8'],
                                 out/'gazebo.log', processes)
        m.wait_for_topics(gazebo)
        m.start_bridges_3(out, processes)
        watchdogs, wd_files = m.watchdogs_3(out)
        m.audit.TOPICS = m.TOPICS
        monitor = m.Monitor3(out)
        monitor.start()
        time.sleep(3)
        monitor.active()
        if monitor.summary()['ground_contacts'] <= 0:
            raise RuntimeError('Gazebo contact stream not active')
        drive = subprocess.Popen([sys.executable, str(Path(m.__file__).resolve()),
                                  '--drive',str(out/'adaptive_trace.json')],
                                 cwd=str(ROOT), stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT, text=True, bufsize=1,
                                 start_new_session=True)
        with (out/'adaptive_gazebo_run.log').open('w', encoding='utf-8') as log:
            m.stream_process(drive, log, monitor)
        m.check_finish(adapted, monitor)
        state['final_odom_errors_m'] = {
            robot: round(m.math.dist(m.audit.xy(robot),
                  m.relative_xy(route, len(route)-1, key)), 6)
            for key, robot in m.ROBOTS.items()
        }
        state['outcome'] = 'PASS'
    except BaseException as e:
        state['outcome'] = 'FAIL'
        state['error'] = repr(e)
        state['traceback'] = traceback.format_exc()
        print('STOP:', repr(e), flush=True)
    finally:
        if monitor:
            state['contacts'] = monitor.summary()
            monitor.stop()
        for p in watchdogs:
            if p.poll() is None: p.terminate()
        for p in watchdogs:
            try: p.wait(timeout=5)
            except subprocess.TimeoutExpired: p.kill()
        for f in wd_files: f.close()
        if 'm' in locals():
            m.shutdown_processes(processes)
        state['state_tlog_bytes'] = ((out/'gazebo_log'/'state.tlog').stat().st_size
             if (out/'gazebo_log'/'state.tlog').exists() else 0)
        if state['outcome'] == 'PASS' and not state['state_tlog_bytes']:
            state.update(outcome='FAIL', error='state.tlog missing')
        save(out/'summary.json', state)
        if state['outcome'] == 'PASS':
            (out/'replay.sh').write_text('#!/bin/bash\nset -e\ngz sim -r --playback "'
                                           +str(out/'gazebo_log')+'"\n')
        print('FINAL', state['outcome'], 'RESULT', out/'summary.json', flush=True)
    return 0 if state['outcome'] == 'PASS' else 1

if __name__ == '__main__':
    raise SystemExit(main())
