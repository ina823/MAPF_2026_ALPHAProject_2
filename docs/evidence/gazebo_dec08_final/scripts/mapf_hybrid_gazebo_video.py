#!/usr/bin/env python3
"""Record a genuine GLOBAL_HYBRID_DEV (IL -> Trigger -> CBS) trace as Gazebo state.

Run inside mapf-gazebo-gpu, with ROS Jazzy + /workspace/.venv-mapf sourced,
from any directory:
    python3 /workspace/mapf_results/mapf_hybrid_gazebo_video.py

Requires existing /workspace/mapf_results/mapf_cbs_sync_runner.py and
mapf_final_contact_run.py (previously used and tested). Does not alter either,
the repository algorithms, safety limits, or SDFs. Refuses an already running
Gazebo world, a failed/not-triggered Hybrid run, invalid movements, and any
observed inter-robot contact. Headless Gazebo records state.tlog for GUI replay.

This is PHYSICAL WAYPOINT REPLAY OF AN OFFLINE HYBRID TRACE, not an online
IL/Monitor/CBS ROS controller. The world is an open floor without MAPF walls.
"""
from __future__ import annotations
import json
import math
import os
import queue
import re
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

ROOT = Path('/workspace/MAPF_2026_ALPHAProject_2')
WORK = Path('/workspace/mapf_results')
WORLD = Path('/workspace/mapf_worlds/intersection_2robots_contacts_video.sdf')
SYNC = WORK / 'mapf_cbs_sync_runner.py'
AUDIT = WORK / 'mapf_final_contact_run.py'
SOLVER = Path('/workspace/third_party/multi_agent_path_planning/centralized/cbs')
SCENARIO = ROOT / 'scenarios/controlled/scenario_intersection_n2.json'
ROBOT_NAMES = {'0': 'vehicle_blue', '1': 'vehicle_green'}
BRIDGES = [
    ('mapf_cmd_vel_bridge_vehicle_blue', '/model/vehicle_blue/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'),
    ('mapf_odom_bridge_vehicle_blue', '/model/vehicle_blue/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry'),
    ('mapf_cmd_vel_bridge_vehicle_green', '/model/vehicle_green/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'),
    ('mapf_odom_bridge_vehicle_green', '/model/vehicle_green/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry'),
    ('mapf_clock_bridge', '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'),
]


def cmd(argv, timeout=20, env=None):
    return subprocess.run(argv, cwd=str(ROOT), text=True, capture_output=True,
                          check=False, timeout=timeout, env=env)


def require_files():
    for p in (ROOT, WORK, WORLD, SYNC, AUDIT, SOLVER, SCENARIO):
        if not p.exists():
            raise RuntimeError('MISSING FILE: '+str(p))


def no_existing_gazebo():
    p = cmd(['ps', '-eo', 'comm=,args='], timeout=8)
    if p.returncode != 0:
        raise RuntimeError('cannot inspect running Gazebo processes')
    existing = []
    for line in p.stdout.splitlines():
        # CLI process name can be ruby, gz sim, or gz-sim-server.
        if re.search(r'\bgz\s+sim\s+(?:-r|-s|--|server|gui)|\bgz-sim-server\b', line):
            if 'ps -eo' not in line:
                existing.append(line.strip())
    if existing:
        raise RuntimeError('Gazebo is still running. Close the old playback / Gazebo '
                           'in terminal 1 (Ctrl+C), then rerun. Found: '
                           + ' | '.join(existing[:4]))


def load_hybrid(path):
    obj = json.loads(path.read_text(encoding='utf-8'))
    sources = obj.get('action_sources')
    trajectory = obj.get('trajectory')
    transitions = obj.get('transitions') or []
    calls = obj.get('cbs_calls') or []
    if obj.get('mode') != 'GLOBAL_HYBRID_DEV':
        raise RuntimeError('Not the expected real Global Hybrid DEV runner')
    if obj.get('verdict') != 'PASS' or obj.get('termination') != 'SUCCESS':
        raise RuntimeError('Global Hybrid did not PASS: '+str(obj.get('first_failed_check')))
    if not obj.get('all_at_goal') or len(trajectory or []) != len(sources or [])+1:
        raise RuntimeError('Malformed or incomplete Hybrid trace')
    if not (sources and 'IL' in sources and 'CBS' in sources):
        raise RuntimeError('Hybrid trace must contain both IL and CBS steps')
    if not any(x.get('to') == 'TRIGGER' for x in transitions):
        raise RuntimeError('Real DeadlockMonitor trigger missing')
    if not calls or not all(c.get('accepted') is True and c.get('status') == 'success' for c in calls):
        raise RuntimeError('CBS calls are missing or Path Guard rejected a plan')
    if trajectory[0] != {'0': [3,1], '1':[1,3]}:
        raise RuntimeError(f'SDF start positions do not match Hybrid trace: {trajectory[0]}')
    if trajectory[-1] != {'0': [3,5], '1':[5,3]}:
        raise RuntimeError(f'Final cells do not match SDF demo: {trajectory[-1]}')
    if len(trajectory) > 60:
        raise RuntimeError('Trace too long for the 2-robot video demo')
    for i, (a,b) in enumerate(zip(trajectory,trajectory[1:]), 1):
        if set(a) != set(ROBOT_NAMES) or set(b) != set(ROBOT_NAMES):
            raise RuntimeError('Agent IDs changed')
        for key in ROBOT_NAMES:
            if sum(abs(u-v) for u,v in zip(a[key],b[key])) > 1:
                raise RuntimeError(f'Invalid robot movement t={i} {key}: {a[key]} -> {b[key]}')
        if len(set(map(tuple,b.values()))) != 2:
            raise RuntimeError(f'Vertex collision t={i}')
        if a['0'] == b['1'] and a['1'] == b['0']:
            raise RuntimeError(f'Edge swap t={i}')
    return obj


def make_hybrid_trace(folder):
    env = dict(os.environ, PYTHONHASHSEED='0')
    folder.joinpath('episodes').mkdir(parents=True)
    args=[sys.executable, '-m','scripts.run_corridor_hybrid_e2e',
          '--solver-root',str(SOLVER),'--scenario',str(SCENARIO),
          '--out-root',str(folder/'episodes'),'--timeout-sec','30',
          '--max-steps','80']
    print('1/3  Running real NavHint IL -> Monitor -> CBS + Path Guard ...', flush=True)
    with (folder/'hybrid_generation.log').open('w') as output:
        proc=subprocess.run(args,cwd=str(ROOT),env=env,stdout=output,stderr=subprocess.STDOUT,
                            timeout=200,check=False)
    result_files=list((folder/'episodes').glob('*/result.json'))
    if proc.returncode or len(result_files)!=1:
        raise RuntimeError('Global Hybrid run did not PASS. See '+str(folder/'hybrid_generation.log'))
    episode=result_files[0]
    obj=load_hybrid(episode)
    print(f"HYBRID VERIFIED: steps={len(obj['action_sources'])}, "
          f"trigger={obj['first_trigger']}, IL={obj['action_sources'].count('IL')}, "
          f"CBS={obj['action_sources'].count('CBS')}",flush=True)
    (folder/'hybrid_trace.json').write_text(json.dumps(obj,ensure_ascii=False,indent=2),encoding='utf-8')
    return obj


def start_process(args, logfile, processes):
    log=open(logfile,'w',encoding='utf-8')
    proc=subprocess.Popen(args,cwd=str(ROOT),stdout=log,stderr=subprocess.STDOUT,
                          start_new_session=True)
    processes.append((proc,log))
    return proc


def shutdown_processes(processes):
    for proc,_ in reversed(processes):
        if proc.poll() is None:
            try:os.killpg(proc.pid,signal.SIGTERM)
            except ProcessLookupError:pass
    for proc,log in reversed(processes):
        try:proc.wait(timeout=6)
        except subprocess.TimeoutExpired:
            try:os.killpg(proc.pid,signal.SIGKILL)
            except ProcessLookupError:pass
            try:proc.wait(timeout=3)
            except subprocess.TimeoutExpired:pass
        log.close()


def wait_for_gazebo(proc):
    from mapf_final_contact_run import TOPICS
    end=time.monotonic()+85
    while time.monotonic()<end:
        if proc.poll() is not None:
            raise RuntimeError(f'Gazebo exited early with {proc.returncode}; inspect gazebo.log')
        try:
            out=cmd(['gz','topic','-l'],timeout=12)
            if out.returncode==0 and set(TOPICS).issubset(set(out.stdout.splitlines())):
                print('Gazebo Contact world READY (8 sensors)',flush=True)
                return
        except subprocess.TimeoutExpired:pass
        time.sleep(2)
    raise RuntimeError('Gazebo Contact world did not start (check gazebo.log)')


def start_bridges(folder,processes):
    existing=set(cmd(['ros2','node','list'],timeout=15).stdout.splitlines())
    for name,spec in BRIDGES:
        if '/'+name in existing:
            print('BRIDGE REUSED:',name,flush=True)
            continue
        args=['ros2','run','ros_gz_bridge','parameter_bridge',spec,
              '--ros-args','-r','__node:='+name]
        start_process(args,folder/(name+'.log'),processes)
        print('BRIDGE STARTED:',name,flush=True)
    time.sleep(4)


def watchdog_ready():
    from mapf_final_contact_run import watchdog,xy
    for robot in ROBOT_NAMES.values():
        st=watchdog(robot)
        if st.get('state')!='READY' or st.get('fault') is not None or st.get('health')!='OK':
            raise RuntimeError(f'Watchdog not READY/OK: {robot} {st}')
        pose=xy(robot)
        if math.hypot(*pose)>0.25:
            raise RuntimeError(f'Robot not at SDF start (local odom): {robot} {pose}')
        print('READY:',robot,'local odom',pose,flush=True)


def video_drive(path):
    # Existing tested worker performs requested waypoint motion with Watchdog
    # and physical-stop verification, in a fresh ROS process for each robot.
    from mapf_cbs_sync_runner import launch_phase
    data=load_hybrid(Path(path))
    route=data['trajectory']
    sources=data['action_sources']
    transitions=data.get('transitions',[])
    for i in range(1,len(route)):
        for tr in transitions:
            if tr.get('t') == i-1 and tr.get('to')=='TRIGGER':
                print(f"*** DEADLOCK TRIGGER t={tr['t']}: {tr.get('reason')} ***",flush=True)
                time.sleep(2)
        changed=[key for key in ROBOT_NAMES if route[i][key]!=route[i-1][key]]
        print(f'--- Hybrid t={i} source={sources[i-1]} moved={changed or "WAIT"} ---',flush=True)
        if len(changed)==2:
            # Strict stage barrier: if a target is the other robot's old cell,
            # that robot must vacate before the first robot approaches it.
            if route[i]['0']==route[i-1]['1']:
                changed=['1','0']
            elif route[i]['1']==route[i-1]['0']:
                changed=['0','1']
        for key in changed:
            launch_phase(route,i,[key])
        if not changed:
            time.sleep(1)
    print('HYBRID GAZEBO WAYPOINTS FINISHED',flush=True)


def stream_process(proc, saved_log, monitor):
    q=queue.Queue()
    def reader():
        for line in proc.stdout:
            saved_log.write(line)
            saved_log.flush()
            q.put(line.rstrip('\n'))
    thread=threading.Thread(target=reader,daemon=True)
    thread.start()
    started=time.monotonic()
    while proc.poll() is None:
        while not q.empty():print(q.get(),flush=True)
        monitor.active()
        if monitor.summary()['robot_to_robot_contacts']:
            try:os.killpg(proc.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            raise RuntimeError('ROBOT-TO-ROBOT CONTACT detected; aborted replay')
        if time.monotonic()-started>600:
            try:os.killpg(proc.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            raise RuntimeError('Drive exceeded 10 minutes; aborted')
        time.sleep(.1)
    thread.join(timeout=5)
    while not q.empty():print(q.get(),flush=True)
    if proc.returncode:
        raise RuntimeError(f'Hybrid waypoint replay failed (exit {proc.returncode})')


def make_replay_command(folder):
    script=folder/'replay.sh'
    script.write_text('#!/bin/bash\nset -e\n'
      +f'gz sim -r --playback "{folder}/gazebo_log"\n',encoding='utf-8')
    script.chmod(0o755)
    latest=WORK/'hybrid_video_latest'
    if latest.is_symlink():latest.unlink()
    if not latest.exists():latest.symlink_to(folder,target_is_directory=True)
    return script


def main():
    if len(sys.argv)==3 and sys.argv[1]=='--drive':
        video_drive(sys.argv[2]);return 0
    if len(sys.argv)!=1:
        raise RuntimeError('Usage: python3 mapf_hybrid_gazebo_video.py')
    sys.path.insert(0,str(WORK))
    require_files()
    no_existing_gazebo()
    folder=WORK/('hybrid_video_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    folder.mkdir(parents=True)
    children=[]
    owned_watchdogs=[]
    watchdog_logs=[]
    monitor=None
    drive_proc=None
    report={'outcome':'INCOMPLETE', 'experiment':'Global Hybrid DEV offline trace replay in Gazebo',
            'method':'actual IL+DeadlockMonitor+CBS+PathGuard trace; staged physical waypoint replay',
            'world':'open floor with 2 physical diff_drive robots',
            'folder':str(folder)}
    try:
        hybrid=make_hybrid_trace(folder)
        report['hybrid_episode']={'mode':hybrid.get('mode'), 'verdict':hybrid['verdict'],
             'trigger':hybrid['first_trigger'], 'sources':hybrid['action_sources'],
             'transitions':hybrid['transitions']}
        print('2/3  Recording headless Gazebo + replaying validated Hybrid path...',flush=True)
        gazebo=start_process(['gz','sim','-r','-s','--record-path',str(folder/'gazebo_log'),
                              str(WORLD),'--force-version','8'],folder/'gazebo.log',children)
        wait_for_gazebo(gazebo)
        start_bridges(folder,children)
        from mapf_final_contact_run import wait_watchdogs,Monitor,watchdog,validate_report
        owned_watchdogs,watchdog_logs=wait_watchdogs(folder)
        time.sleep(3)
        watchdog_ready()
        monitor=Monitor(folder)
        monitor.start()
        time.sleep(3)
        if not monitor.summary()['ground_contacts']:
            raise RuntimeError('Contact monitoring did not observe ground contact')
        data_path=folder/'hybrid_trace.json'
        drive_log=(folder/'hybrid_gazebo_run.log').open('w',encoding='utf-8')
        try:
            drive_proc=subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--drive',str(data_path)],
                                        cwd=str(ROOT),stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                        text=True,bufsize=1,start_new_session=True)
            stream_process(drive_proc,drive_log,monitor)
        finally:
            drive_log.close()
        time.sleep(1)
        monitor.active()
        report['robots']={}
        validate_report(report,monitor)
        report['outcome']='PASS'
        print('HYBRID WAYPOINTS + CONTACT AUDIT PASS',flush=True)
    except BaseException as err:
        report['error']=str(err)
        print('RUN NOT COMPLETE:',err,flush=True)
    finally:
        if drive_proc and drive_proc.poll() is None:
            try:os.killpg(drive_proc.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            try:drive_proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:os.killpg(drive_proc.pid,signal.SIGKILL)
                except ProcessLookupError:pass
        if monitor:
            report['contacts']=monitor.summary()
            monitor.stop()
        for proc in owned_watchdogs:
            if proc.poll() is None:proc.terminate()
        for proc in owned_watchdogs:
            try:proc.wait(timeout=4)
            except subprocess.TimeoutExpired:proc.kill()
        for f in watchdog_logs:f.close()
        shutdown_processes(children)
        time.sleep(1)
        log=folder/'gazebo_log'/'state.tlog'
        report['gazebo_log_exists']=log.is_file() and log.stat().st_size>0
        report['gazebo_state_log']=str(log)
        report['gazebo_log_bytes']=log.stat().st_size if log.is_file() else 0
        if report['outcome']=='PASS' and not report['gazebo_log_exists']:
            report['outcome']='INCOMPLETE'
            report['error']='Gazebo state.tlog not saved; check gazebo.log'
        (folder/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
        if report['outcome']=='PASS':
            replay_script=make_replay_command(folder)
            print('HYBRID VIDEO RECORD PASS',flush=True)
            print('REPLAY:',f'bash {replay_script}',flush=True)
            print('Press Video Recorder in Gazebo GUI to save the MP4.',flush=True)
        else:
            print('FAILED - check:',folder/'summary.json',flush=True)
    return 0 if report['outcome']=='PASS' else 1


if __name__=='__main__':
    try:raise SystemExit(main())
    except Exception as exc:
        print('PRECHECK ERROR:',exc,file=sys.stderr,flush=True)
        raise SystemExit(1)
