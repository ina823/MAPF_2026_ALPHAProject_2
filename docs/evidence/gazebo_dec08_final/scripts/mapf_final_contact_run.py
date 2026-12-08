#!/usr/bin/env python3
"""One-command final MAPF Gazebo collision-audited replay.

Reuses the previously tested mapf_cbs_sync_runner.py without modifying project
algorithms or Watchdog safety thresholds. Starts any missing Watchdog nodes,
subscribes to all 8 Gazebo contact sensors, runs staged CBS plan, checks final
pose, twist, and watchdog health, and writes a JSON report.

Run inside the Docker container with ROS 2 Jazzy sourced and Gazebo contact world
already running.  Does NOT claim fully concurrent t=3 motion; current existing
runner stages t=3 blue then green for physical clearance.
"""
import json
import math
import os
from pathlib import Path
import queue
import re
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime

ROOT = Path('/workspace/MAPF_2026_ALPHAProject_2')
WORK = Path('/workspace/mapf_results')
RUNNER = WORK / 'mapf_cbs_sync_runner.py'
WORLD = 'intersection_2robots_contacts.sdf'
ROBOTS = ('vehicle_blue', 'vehicle_green')
LINKS = ('chassis', 'left_wheel', 'right_wheel', 'caster')
TOPICS = [f'/world/diff_drive/model/{robot}/link/{link}/sensor/mapf_contact_monitor/contact'
          for robot in ROBOTS for link in LINKS]
TARGETS = {'vehicle_blue': (16.0, 0.0), 'vehicle_green': (0.0, -16.0)}


def invoke(args, seconds=15):
    return subprocess.run(args, cwd=str(ROOT), capture_output=True,
                          text=True, timeout=seconds, check=False)


class Monitor:
    def __init__(self, folder):
        self.folder = folder
        self.lock = threading.Lock()
        self.packets = 0
        self.ground = 0
        self.cross_contacts = 0
        self.cross_samples = []
        self.other = 0
        self.errors = []
        self.mode = ''
        self.node = None
        self.processes = []
        self.threads = []
        self.outfiles = []
        self.callbacks = []

    def pair(self, a, b, topic):
        if not a or not b:
            return
        cross = (('vehicle_blue::' in a and 'vehicle_green::' in b)
                 or ('vehicle_green::' in a and 'vehicle_blue::' in b))
        with self.lock:
            if cross:
                self.cross_contacts += 1
                if len(self.cross_samples) < 30:
                    self.cross_samples.append({'topic': topic, 'collision1': a, 'collision2': b})
                if self.cross_contacts == 1:
                    print(f'ROBOT_CONTACT_DETECTED: {a} <-> {b}', flush=True)
            elif 'ground_plane::' in a or 'ground_plane::' in b:
                self.ground += 1
            else:
                self.other += 1

    def start(self):
        # Prefer a single native Gazebo transport subscriber node: much less CPU
        # overhead than eight `gz topic -e` subprocesses on the user's slow CPU.
        try:
            from gz.transport13 import Node
            from gz.msgs10.contacts_pb2 import Contacts
            self.node = Node()
            self.mode = 'gazebo_transport13'
            for topic in TOPICS:
                def callback(msg, topic=topic):
                    with self.lock:
                        self.packets += 1
                    for c in msg.contact:
                        self.pair(c.collision1.name, c.collision2.name, topic)
                if not self.node.subscribe(Contacts, topic, callback):
                    raise RuntimeError('Gazebo subscribe returned false for '+topic)
                self.callbacks.append(callback)
        except ImportError:
            self.mode = 'gz_topic_cli'
            self.node = None
            self._cli_start()
        print('CONTACT MONITOR:', self.mode, 'topics=', len(TOPICS), flush=True)

    def _cli_start(self):
        # Full text is parsed as a stream. Only counts + collision names are
        # retained: no giant high-rate text logs on the external drive.
        for topic in TOPICS:
            err_path = self.folder / ('sensor_' + topic.split('/link/')[1].replace('/', '_')
                                      + '_' + topic.split('/model/')[1].split('/')[0] + '.stderr.log')
            ef = err_path.open('w')
            self.outfiles.append(ef)
            proc = subprocess.Popen(['gz', 'topic', '-e', '-t', topic],
                                    stdout=subprocess.PIPE, stderr=ef,
                                    text=True, bufsize=1)
            self.processes.append(proc)
            t = threading.Thread(target=self._read_cli, args=(proc, topic), daemon=True)
            t.start()
            self.threads.append(t)

    def _read_cli(self, proc, topic):
        # Each ``contact {`` block holds two collision name subblocks.
        current = None
        names = {}
        try:
            for line in proc.stdout:
                s = line.strip()
                if s.startswith('header {') and current is None:
                    # A packet in Gazebo Contacts has a header at top level.
                    with self.lock:
                        self.packets += 1
                if s == 'contact {':
                    current = None
                    names = {}
                elif s == 'collision1 {':
                    current = 'collision1'
                elif s == 'collision2 {':
                    current = 'collision2'
                elif current is not None and s.startswith('name:'):
                    m = re.match(r'name:\s*"([^"]+)"', s)
                    if m:
                        names[current] = m.group(1)
                        current = None
                        if len(names) == 2:
                            self.pair(names['collision1'], names['collision2'], topic)
                            names = {}
        except Exception as exc:
            with self.lock:
                self.errors.append(f'reader {topic}: {exc}')

    def active(self):
        if self.mode == 'gz_topic_cli':
            dead = [(TOPICS[i], p.returncode) for i, p in enumerate(self.processes)
                    if p.poll() is not None]
            if dead:
                raise RuntimeError('Contact subscription process stopped: ' + str(dead))
        if self.errors:
            raise RuntimeError(str(self.errors))

    def summary(self):
        with self.lock:
            return dict(mode=self.mode, topics=len(TOPICS), packets=self.packets,
                        ground_contacts=self.ground,
                        robot_to_robot_contacts=self.cross_contacts,
                        other_contacts=self.other,
                        collision_examples=list(self.cross_samples),
                        errors=list(self.errors))

    def stop(self):
        for p in self.processes:
            if p.poll() is None:
                p.terminate()
        for p in self.processes:
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        for f in self.outfiles:
            f.close()


def wait_watchdogs(log_dir):
    # A watchdog is single owner of real cmd_vel: never launch duplicate nodes.
    p = invoke(['ros2','node','list'])
    if p.returncode != 0:
        raise RuntimeError('ros2 node list failed: '+p.stderr[:500])
    nodes = set(p.stdout.splitlines())
    children, files = [], []
    for robot in ROBOTS:
        name = f'/mapf_watchdog_{robot}'
        if name in nodes:
            print('WATCHDOG EXISTING:', robot, flush=True)
            continue
        log = (log_dir / f'{robot}_watchdog.log').open('w')
        files.append(log)
        process = subprocess.Popen([sys.executable, '-m', 'scripts.run_gz_watchdog',
                                    '--robot-id', robot],cwd=str(ROOT),
                                   stdout=log, stderr=subprocess.STDOUT)
        children.append(process)
        print('WATCHDOG STARTED:', robot, flush=True)
    return children, files


def ros_echo(topic, field):
    result = invoke(['ros2', 'topic', 'echo', topic, '--once', '--field', field], seconds=20)
    if result.returncode != 0:
        raise RuntimeError('ROS read failed: '+topic+' '+result.stdout[-300:]+' '+result.stderr[-300:])
    return result.stdout


def xy(robot):
    t = ros_echo(f'/model/{robot}/odometry','pose.pose.position')
    m = dict(re.findall(r'^\s*([xyz]):\s*([-+\d.eE]+)\s*$', t, re.MULTILINE))
    return float(m['x']), float(m['y'])


def twist(robot):
    t = ros_echo(f'/model/{robot}/odometry', 'twist.twist')
    vals = [float(x) for x in re.findall(r'^\s*[xyz]:\s*([-+\d.eE]+)\s*$', t, re.MULTILINE)]
    if len(vals) != 6:
        raise RuntimeError(f'Unexpected twist format for {robot}: {t}')
    return vals


def watchdog(robot):
    t = ros_echo(f'/mapf/{robot}/watchdog_status','data')
    m = re.search(r'\{.*\}', t, re.S)
    if not m:
        raise RuntimeError('Watchdog status has no JSON: '+t[:350])
    return json.loads(m.group(0))


def validate_report(result, monitor):
    for robot, target in TARGETS.items():
        x, y = xy(robot)
        err = math.hypot(x-target[0], y-target[1])
        velocities = twist(robot)
        status = watchdog(robot)
        result['robots'][robot] = {
            'odom_position': [x,y], 'odom_target': list(target),
            'position_error_m': round(err,6),
            'velocity_xyz_angular_xyz': velocities,
            'watchdog': {k: status.get(k) for k in ('state','fault','health','stop_check')},
        }
        if err > 0.05:
            raise RuntimeError(f'{robot}: final odometry position error {err:.3f}m > 0.05m')
        if any(abs(v)>0.02 for v in velocities):
            raise RuntimeError(f'{robot}: nonzero final twist {velocities}')
        if status.get('state')!='READY' or status.get('fault') is not None or status.get('health')!='OK':
            raise RuntimeError(f'{robot}: watchdog not READY/OK: {status}')
        print(f'FINAL {robot}: error={err:.4f}m, stopped, watchdog READY', flush=True)
    stats = monitor.summary()
    if stats['packets'] == 0 or stats['ground_contacts'] == 0:
        raise RuntimeError('Contact monitoring had no confirmed live ground contacts; inconclusive')
    if stats['robot_to_robot_contacts']:
        raise RuntimeError(f"ROBOT COLLISION DETECTED: {stats['robot_to_robot_contacts']} contact pairs")


def main():
    WORK.mkdir(parents=True,exist_ok=True)
    if not RUNNER.is_file():
        raise RuntimeError(f'Existing verified runner missing: {RUNNER}')
    ps=invoke(['ps','-eo','args'],seconds=5)
    if WORLD not in ps.stdout or 'gz sim' not in ps.stdout:
        raise RuntimeError('Contact world not running. Start intersection_2robots_contacts.sdf first.')
    topics=invoke(['gz','topic','-l'],seconds=15)
    if topics.returncode:
        raise RuntimeError('gz topic -l failed: '+topics.stderr[:400])
    present=set(topics.stdout.splitlines())
    missing=[topic for topic in TOPICS if topic not in present]
    if missing:
        raise RuntimeError('Missing contact topics: '+repr(missing))

    folder=WORK/('collision_audit_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    folder.mkdir()
    report={'outcome':'INCOMPLETE','source':'CBS staged barrier runner',
            'world':WORLD,'sensor_topics':TOPICS,'robots':{},
            'collision_monitor':{},'execution_returncode':None}
    print('AUDIT FOLDER:',folder,flush=True)
    children, child_files = [], []
    monitor=Monitor(folder)
    run_proc=None
    log_file=None
    error=None
    try:
        children, child_files=wait_watchdogs(folder)
        time.sleep(2)
        for robot in ROBOTS:
            st=watchdog(robot)
            if not(st.get('state')=='READY' and st.get('fault') is None and st.get('health')=='OK'):
                raise RuntimeError(f'{robot} Watchdog is not READY: {st}')
        for robot in ROBOTS:
            start=xy(robot)
            if math.hypot(*start)>0.25:
                raise RuntimeError(f'{robot}: expected reset local odometry (0,0); got {start}')
        monitor.start()
        time.sleep(3)
        monitor.active()
        initial=monitor.summary()
        if initial['packets'] == 0 or initial['ground_contacts']==0:
            raise RuntimeError('Contact sensors did not stream ground contacts after subscription')
        print('CONTACT STREAM VERIFIED: baseline ground contacts',initial['ground_contacts'], flush=True)
        log_file=(folder/'cbs_run.log').open('w')
        run_proc=subprocess.Popen([sys.executable,str(RUNNER),'--run'],cwd=str(ROOT),
                                  stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                  text=True,bufsize=1,start_new_session=True)
        output_queue=queue.Queue()
        def read_run_output():
            for line in run_proc.stdout:
                log_file.write(line)
                log_file.flush()
                output_queue.put(line.rstrip('\n'))
        th=threading.Thread(target=read_run_output,daemon=True)
        th.start()
        start_mono=time.monotonic()
        while run_proc.poll() is None:
            while not output_queue.empty():
                print(output_queue.get(),flush=True)
            monitor.active()
            if monitor.summary()['robot_to_robot_contacts']:
                os.killpg(run_proc.pid,signal.SIGTERM)
                raise RuntimeError('Collision detected in live contact sensors; run stopped')
            if time.monotonic()-start_mono>360:
                os.killpg(run_proc.pid,signal.SIGTERM)
                raise RuntimeError('Timed out (>360s); run stopped')
            time.sleep(0.1)
        th.join(timeout=3)
        while not output_queue.empty():
            print(output_queue.get(),flush=True)
        report['execution_returncode']=run_proc.returncode
        if run_proc.returncode != 0:
            raise RuntimeError('CBS runner failed: exit '+str(run_proc.returncode))
        time.sleep(1)
        monitor.active()
        validate_report(report,monitor)
        report['outcome']='PASS: staged CBS run, final poses and stops, and NO ROBOT-TO-ROBOT CONTACT OBSERVED in 8 monitored contact topics'
    except BaseException as exc:
        error=str(exc)
        print('AUDIT INCOMPLETE/FAILED:',error,flush=True)
        report['error']=error
    finally:
        if run_proc and run_proc.poll() is None:
            try: os.killpg(run_proc.pid,signal.SIGTERM)
            except ProcessLookupError: pass
        if run_proc:
            try:run_proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:os.killpg(run_proc.pid,signal.SIGKILL)
                except ProcessLookupError:pass
        monitor.stop()
        report['collision_monitor']=monitor.summary()
        if log_file: log_file.close()
        for child in children:
            if child.poll() is None:child.terminate()
        for child in children:
            try:child.wait(timeout=3)
            except subprocess.TimeoutExpired: child.kill()
        for f in child_files:f.close()
        path=folder/'summary.json'
        path.write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
        print('SUMMARY:',path,flush=True)
        print('AUDIT RESULT:',report['outcome'],flush=True)
    return 0 if report['outcome'].startswith('PASS:') else 1


if __name__=='__main__':
    try:raise SystemExit(main())
    except Exception as exc:
        print('PRECHECK FAILED:',exc,file=sys.stderr,flush=True)
        raise SystemExit(1)
