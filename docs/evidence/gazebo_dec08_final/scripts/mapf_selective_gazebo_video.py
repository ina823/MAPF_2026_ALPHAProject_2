#!/usr/bin/env python3
"""Real Selective Hybrid P3F (3 robots) -> staged Gazebo waypoint replay + state.tlog.

Run from ROS2 Jazzy Docker environment:
  PYTHONHASHSEED=0 python3 /workspace/mapf_results/mapf_selective_gazebo_video.py

This is OFFLINE real IL->Monitor->Selective subset CBS->IL resume followed by
physical Gazebo waypoint replay, not an online ROS Selective Hybrid controller.
Gazebo world is an OPEN FLOOR, not a physical implementation of the map walls.
"""
from __future__ import annotations
import copy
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
import xml.etree.ElementTree as ET
from datetime import datetime
from pathlib import Path

ROOT = Path('/workspace/MAPF_2026_ALPHAProject_2')
WORK = Path('/workspace/mapf_results')
SOURCE_WORLD = Path('/workspace/mapf_worlds/intersection_2robots_contacts_video.sdf')
SOLVER = Path('/workspace/third_party/multi_agent_path_planning/centralized/cbs')
ROBOTS = {'0':'vehicle_blue', '1':'vehicle_green', '2':'vehicle_yellow'}
LINKS = ('chassis', 'left_wheel', 'right_wheel', 'caster')
TOPICS = [f'/world/diff_drive/model/{robot}/link/{link}/sensor/mapf_contact_monitor/contact'
          for robot in ROBOTS.values() for link in LINKS]

sys.path.insert(0, str(WORK))
sys.path.insert(0, str(ROOT))
from mapf_hybrid_gazebo_video import (  # reuse existing Gazebo orchestration
    no_existing_gazebo, start_process, shutdown_processes, cmd,
)
import mapf_final_contact_run as audit


def stream_process(proc, saved_log, monitor):
    """Stream child output with deadline + contact checks; log writes on main thread.

    Unlike the original helper, the reader thread never touches saved_log,
    so a timeout cannot close the log while another thread is writing it.
    Child waypoint workers share the --drive process group for clean shutdown.
    """
    lines = queue.Queue()
    def read_lines():
        try:
            for line in proc.stdout:
                lines.put(line)
        finally:
            lines.put(None)
    reader = threading.Thread(target=read_lines, daemon=True)
    reader.start()
    began = time.monotonic()
    reader_finished = False

    def drain():
        nonlocal reader_finished
        while True:
            try: line = lines.get_nowait()
            except queue.Empty: break
            if line is None:
                reader_finished = True
            else:
                saved_log.write(line)
                saved_log.flush()
                print(line, end='', flush=True)

    try:
        while proc.poll() is None:
            drain()
            monitor.active()
            if monitor.summary()['robot_to_robot_contacts']:
                raise RuntimeError('ROBOT-TO-ROBOT CONTACT detected; aborted replay')
            if time.monotonic() - began > 1800:
                raise RuntimeError('Drive exceeded 30 minutes; aborted')
            time.sleep(0.1)
        reader.join(timeout=5)
        drain()
        if proc.returncode:
            raise RuntimeError(f'Selective waypoint replay failed (exit {proc.returncode})')
    except BaseException:
        if proc.poll() is None:
            try: os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError: pass
            try: proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try: os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError: pass
                proc.wait(timeout=5)
        reader.join(timeout=5)
        drain()
        raise


def dump(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')


def generate_real_selective(folder):
    if os.environ.get('PYTHONHASHSEED') != '0':
        raise RuntimeError('Run with PYTHONHASHSEED=0 (environment set BEFORE Python starts)')
    from scripts import run_selective_p3_dev as p3
    from scripts import run_selective_real_e2e_dev as base
    pre = base.preflight(SOLVER)
    if pre['problems']:
        raise RuntimeError('Selective preflight refused: ' + ', '.join(pre['problems']))
    print('1/3 Computing real 3-agent Selective Hybrid P3F (IL, WFG, L0 CBS, Path Guard, resume)...',flush=True)
    out=folder/'selective_solver'
    out.mkdir()
    # p3.run already returns the fully recorded Selective episode, not a run wrapper.
    rec=p3.run('P3F', SOLVER, out)
    rec['partial_checks']=base.partial_checks(rec)
    rec['generic_checks']=base.generic_checks(rec)
    rec['fallback_checks']=base.fallback_checks(rec)
    cl=p3.p3_checks(rec)
    rec['p3_evaluation']=cl
    serial=base._jsonable(rec)
    dump(folder/'selective_trace.json', serial)
    srs=rec.get('selective_records', [])
    sel=srs[0] if srs else {}
    route=serial.get('trajectory', [])
    group=sel.get('executed_group') or []
    outside=sel.get('outside_held') or []
    print(f'SELECTIVE RESULT: class={cl.get("class")} {cl.get("reason")}; '
          f'termination={rec.get("termination")}; trigger={sel.get("trigger_t")}; '
          f'CBS group={group}; outside={outside}; route steps={max(0,len(route)-1)}',flush=True)
    if ((cl.get('class'), cl.get('reason')) not in (
            ('A', 'P3_FULL_SUCCESS'),
            ('D', 'OUTSIDE_AT_GOAL_OR_NEVER_MOVED (not a P3 case)'),
        )
        or rec.get('termination') != 'SUCCESS' or not rec.get('all_at_goal')
        or rec['partial_checks']['verdict'] != 'PASS'
        or rec['generic_checks']['verdict'] != 'PASS'
        or sel.get('outcome') not in ('EXECUTE:L0', 'EXECUTE:L1')
        or sel.get('real_subset_cbs_called') is not True
        or not (0 < len(group) < len(ROBOTS)) or not outside):
        raise RuntimeError('Real P3F Selective success criteria not met. Inspect selective_trace.json; no video labelled PASS.')
    if not route or len(route) > 70 or set(route[0]) != set(ROBOTS):
        raise RuntimeError('Unexpected Selective trace length or agent IDs')
    if len(serial.get('action_sources',[])) != len(route)-1:
        raise RuntimeError('Invalid trajectory/action source length')
    for t, (a,b) in enumerate(zip(route,route[1:]),1):
        if set(a)!=set(ROBOTS) or set(b)!=set(ROBOTS):
            raise RuntimeError(f'Invalid agent IDs at t={t}')
        if len(set(map(tuple,b.values())))!=len(ROBOTS):
            raise RuntimeError(f'Grid vertex overlap at t={t}')
        for k in ROBOTS:
            if sum(abs(x-y) for x,y in zip(a[k],b[k])) > 1:
                raise RuntimeError(f'Invalid move at t={t}, robot {k}')
        for k in ROBOTS:
            for other in ROBOTS:
                if k!=other and a[k]==b[other] and b[k]==a[other]:
                    raise RuntimeError(f'Grid edge swap at t={t}: {k},{other}')
    print('REAL SELECTIVE TRACE VERIFIED: real partial-group CBS, safety and final success',flush=True)
    return serial


def make_3robot_world(folder, route):
    if not SOURCE_WORLD.is_file():
        raise RuntimeError(f'Missing 5Hz contact world: {SOURCE_WORLD}')
    root=ET.parse(SOURCE_WORLD).getroot()
    world=root.find('world')
    if world is None: raise RuntimeError('No SDF <world>')
    models={x.get('name'):x for x in world.findall('model')}
    for required in ('vehicle_blue','vehicle_green'):
        if required not in models: raise RuntimeError('Missing '+required)
    yellow_text=ET.tostring(copy.deepcopy(models['vehicle_green']),encoding='unicode')
    yellow_text=yellow_text.replace('vehicle_green','vehicle_yellow')
    yellow=ET.fromstring(yellow_text)
    if yellow.get('name')!='vehicle_yellow': raise RuntimeError('Clone rename failed')
    # Make the third robot visually distinguishable: recolor existing model visuals.
    for visual in yellow.findall('.//visual'):
        mat=visual.find('material')
        if mat is None: mat=ET.SubElement(visual,'material')
        for label, value in [('ambient','0.9 0.65 0.03 1'),('diffuse','1 0.8 0.04 1')]:
            entry=mat.find(label)
            if entry is None: entry=ET.SubElement(mat,label)
            entry.text=value
    world.append(yellow)
    models={x.get('name'):x for x in world.findall('model')}
    for key,robot in ROBOTS.items():
        row,col=route[0][key]
        model=models[robot]
        pose=model.find('pose')
        if pose is None: pose=ET.SubElement(model,'pose')
        pose.text=f'{col*4.0:.6f} {-row*4.0:.6f} 0.325 0 0 0'
    out=folder/'selective_p3f_3robots_contacts.sdf'
    ET.ElementTree(root).write(out,encoding='utf-8',xml_declaration=True)
    print('3-ROBOT WORLD:',out,flush=True)
    return out


def start_bridges_3(folder, processes):
    specs=[]
    for robot in ROBOTS.values():
        specs.extend([
            (f'mapf_cmd_vel_bridge_{robot}', f'/model/{robot}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'),
            (f'mapf_odom_bridge_{robot}', f'/model/{robot}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry'),
        ])
    specs.append(('mapf_clock_bridge','/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'))
    existing=set(cmd(['ros2','node','list'],timeout=15).stdout.splitlines())
    for name,spec in specs:
        if '/'+name in existing:
            print('BRIDGE REUSED:',name,flush=True)
        else:
            start_process(['ros2','run','ros_gz_bridge','parameter_bridge',spec,
                           '--ros-args','-r','__node:='+name],folder/(name+'.log'),processes)
            print('BRIDGE STARTED:',name,flush=True)
    time.sleep(4)


def watchdogs_3(folder):
    nodes=set(cmd(['ros2','node','list'],timeout=15).stdout.splitlines())
    processes=[]
    files=[]
    for robot in ROBOTS.values():
        if '/mapf_watchdog_'+robot in nodes:
            print('WATCHDOG REUSED:',robot,flush=True)
        else:
            f=(folder/f'watchdog_{robot}.log').open('w')
            files.append(f)
            p=subprocess.Popen([sys.executable,'-m','scripts.run_gz_watchdog','--robot-id',robot],
                               cwd=str(ROOT),stdout=f,stderr=subprocess.STDOUT)
            processes.append(p)
            print('WATCHDOG STARTED:',robot,flush=True)
    time.sleep(6)
    for robot in ROBOTS.values():
        status=audit.watchdog(robot)
        pose=audit.xy(robot)
        if (status.get('state')!='READY' or status.get('fault') is not None
            or status.get('health')!='OK' or math.hypot(*pose)>0.25):
            raise RuntimeError(f'{robot}: not at ready initial position, state={status}, pose={pose}')
    return processes,files


class Monitor3(audit.Monitor):
    def pair(self,a,b,topic):
        if not a or not b: return
        aa=next((robot for robot in ROBOTS.values() if robot+'::' in a),None)
        bb=next((robot for robot in ROBOTS.values() if robot+'::' in b),None)
        with self.lock:
            if aa and bb and aa!=bb:
                self.cross_contacts += 1
                if len(self.cross_samples)<30:
                    self.cross_samples.append({'topic':topic,'collision1':a,'collision2':b})
                if self.cross_contacts==1:
                    print('ROBOT-TO-ROBOT CONTACT:',a,b,flush=True)
            elif 'ground_plane::' in a or 'ground_plane::' in b:
                self.ground += 1
            else:
                self.other += 1


def wait_for_topics(proc):
    until=time.monotonic()+100
    while time.monotonic()<until:
        if proc.poll() is not None:
            raise RuntimeError('Gazebo exited early, see gazebo.log')
        try:
            p=cmd(['gz','topic','-l'],timeout=12)
            if p.returncode==0 and set(TOPICS).issubset(set(p.stdout.splitlines())):
                print('CONTACT TOPICS READY: 12',flush=True)
                return
        except subprocess.TimeoutExpired:
            pass
        time.sleep(2)
    raise RuntimeError('12 Contact Sensor topics missing, inspect gazebo.log')


def relative_xy(route,t,k):
    start=route[0][k]
    now=route[t][k]
    return ((now[1]-start[1])*4.0,-(now[0]-start[0])*4.0)


def do_stage(route,t,k):
    prev=relative_xy(route,t-1,k)
    target=relative_xy(route,t,k)
    if prev==target:return
    robot=ROBOTS[k]
    args=[sys.executable,str(Path(__file__).resolve()),'--worker',robot,str(t),
          *[str(x) for x in (*prev,*target)]]
    print(f'MOVE t={t} {robot}: {prev} -> {target}',flush=True)
    p=subprocess.Popen(args,cwd=str(ROOT),start_new_session=False)
    try:
        code=p.wait(timeout=90)
        if code != 0:raise RuntimeError(f'Robot worker failed at t={t} {robot} (exit {code})')
    except BaseException:
        if p.poll() is None:
            try:os.killpg(p.pid,signal.SIGTERM)
            except ProcessLookupError:pass
        raise


def drive(route_data):
    route=route_data['trajectory']
    sources=route_data['action_sources']
    transitions=route_data.get('transitions') or []
    select=route_data['selective_records'][0]
    print('SELECTIVE RECOVERY GROUP:',select.get('executed_group'),
          'OUTSIDE WAIT:',select.get('outside_held'),flush=True)
    for t in range(1,len(route)):
        for tr in transitions:
            if tr.get('to')=='TRIGGER' and tr.get('t')==t-1:
                print(f'*** REAL SELECTIVE TRIGGER t={tr["t"]} ***',flush=True)
                time.sleep(2)
        changing=[k for k in ROBOTS if route[t][k]!=route[t-1][k]]
        print(f'--- t={t} SOURCE={sources[t-1]} movers={changing or "ALL WAIT"} ---',flush=True)
        if not changing:
            time.sleep(.5)
            continue
        remaining=set(changing)
        current={k:list(route[t-1][k]) for k in ROBOTS}
        # Sequential barrier, vacate any destination cell before another robot enters.
        while remaining:
            ready=[k for k in sorted(remaining)
                   if all(current[other]!=route[t][k] for other in ROBOTS if other!=k)]
            if not ready:
                raise RuntimeError(f'No physically safe single-robot movement ordering at t={t}')
            k=ready[0]
            do_stage(route,t,k)
            current[k]=list(route[t][k])
            remaining.remove(k)
    print('SELECTIVE GAZEBO WAYPOINTS FINISHED',flush=True)


def check_finish(route_data,monitor):
    route=route_data['trajectory']
    for key,robot in ROBOTS.items():
        target=relative_xy(route,len(route)-1,key)
        pos=audit.xy(robot)
        err=math.dist(pos,target)
        velocity=audit.twist(robot)
        st=audit.watchdog(robot)
        print(f'FINAL {robot}: expected={target}, measured={pos}, error={err:.4f}m',flush=True)
        if err>.05:raise RuntimeError(f'{robot} final error {err:.3f}m > 0.05m')
        if any(abs(x)>.02 for x in velocity):raise RuntimeError(f'{robot} not stopped')
        if st.get('state')!='READY' or st.get('fault') is not None or st.get('health')!='OK':
            raise RuntimeError(f'{robot} watchdog not ready: {st}')
    s=monitor.summary()
    if s['ground_contacts']<=0 or s['packets']<=0:
        raise RuntimeError('No proven contact stream')
    if s['robot_to_robot_contacts']:
        raise RuntimeError('Inter-robot contact detected')


def main():
    if len(sys.argv)>1 and sys.argv[1]=='--worker':
        if len(sys.argv)!=8:raise RuntimeError('Malformed --worker arguments')
        from mapf_cbs_sync_runner import worker
        robot=sys.argv[2]
        t=int(sys.argv[3])
        px,py,tx,ty=map(float,sys.argv[4:])
        return worker(robot,px,py,tx,ty,t)
    if len(sys.argv)!=1:raise RuntimeError('Usage: python3 mapf_selective_gazebo_video.py')
    WORK.mkdir(parents=True,exist_ok=True)
    for p in (SOLVER, SOURCE_WORLD,WORK/'mapf_hybrid_gazebo_video.py',
              WORK/'mapf_final_contact_run.py',WORK/'mapf_cbs_sync_runner.py'):
        if not p.exists(): raise RuntimeError(f'Missing existing resource: {p}')
    no_existing_gazebo()
    folder=WORK/('selective_video_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    folder.mkdir(parents=True)
    processes=[]
    watchdogs=[]
    wd_files=[]
    monitor=None
    gazebo=None
    state={'outcome':'INCOMPLETE','mode':'real Selective Hybrid P3F offline -> 3-robot Gazebo staged replay',
           'no_map_walls_in_gazebo':True, 'physical_controller_online':False}
    try:
        data=generate_real_selective(folder)
        state['selective']={'class':data['p3_evaluation']['class'],
                             'reason':data['p3_evaluation']['reason'],
                             'steps':len(data['trajectory'])-1,
                             'outcome':data['selective_records'][0]['outcome'],
                             'subset':data['selective_records'][0]['executed_group'],
                             'outside':data['selective_records'][0]['outside_held']}
        world=make_3robot_world(folder,data['trajectory'])
        print('2/3 Starting headless Gazebo recorder and 3 robots...',flush=True)
        gazebo=start_process(['gz','sim','-r','-s','--record-path',str(folder/'gazebo_log'),
                              str(world),'--force-version','8'],folder/'gazebo.log',processes)
        wait_for_topics(gazebo)
        start_bridges_3(folder,processes)
        watchdogs,wd_files=watchdogs_3(folder)
        audit.TOPICS=TOPICS
        monitor=Monitor3(folder)
        monitor.start()
        time.sleep(3)
        monitor.active()
        if monitor.summary()['ground_contacts']==0:
            raise RuntimeError('Contact sensors did not report ground contact')
        print('3/3 Recording real Selective Hybrid trace as 3-robot Gazebo motions...',flush=True)
        proc=subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--drive',
                               str(folder/'selective_trace.json')],cwd=str(ROOT),
                              stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                              text=True,bufsize=1,start_new_session=True)
        with (folder/'selective_gazebo_run.log').open('w') as logfile:
            stream_process(proc,logfile,monitor)
        check_finish(data,monitor)
        state['outcome']='PASS'
    except BaseException as exc:
        import traceback
        state['error']=str(exc)
        state['traceback']=traceback.format_exc()
        print('SELECTIVE VIDEO NOT COMPLETE:',exc,flush=True)
        traceback.print_exc()
    finally:
        if monitor:
            state['contacts']=monitor.summary()
            monitor.stop()
        for p in watchdogs:
            if p.poll() is None:p.terminate()
        for p in watchdogs:
            try:p.wait(timeout=5)
            except subprocess.TimeoutExpired:p.kill()
        for f in wd_files:f.close()
        shutdown_processes(processes)
        time.sleep(1)
        state_path=folder/'gazebo_log'/'state.tlog'
        state['state_tlog_bytes']=state_path.stat().st_size if state_path.is_file() else 0
        if state['outcome']=='PASS' and state['state_tlog_bytes']==0:
            state['outcome']='INCOMPLETE'
            state['error']='No Gazebo state.tlog was produced'
        dump(folder/'summary.json',state)
        if state['outcome']=='PASS':
            replay=folder/'replay.sh'
            replay.write_text('#!/bin/bash\nset -e\n'
                 + f'gz sim -r --playback "{folder}/gazebo_log"\n',encoding='utf-8')
            replay.chmod(0o755)
            latest=WORK/'selective_video_latest'
            if latest.is_symlink(): latest.unlink()
            if latest.exists(): raise RuntimeError('Existing non-symlink selective_video_latest; refusing overwrite')
            latest.symlink_to(folder,target_is_directory=True)
            print('SELECTIVE HYBRID VIDEO RECORD PASS',flush=True)
            print('PLAYBACK:',f'bash {latest}/replay.sh',flush=True)
        else:
            print('FAILED - see',folder/'summary.json',flush=True)
    return 0 if state['outcome']=='PASS' else 1


if __name__=='__main__':
    try:
        if len(sys.argv)>1 and sys.argv[1]=='--drive':
            path=Path(sys.argv[2])
            raise SystemExit(drive(json.loads(path.read_text(encoding='utf-8'))) or 0)
        raise SystemExit(main())
    except Exception as e:
        print('FAILED:',e,file=sys.stderr,flush=True)
        raise SystemExit(1)
