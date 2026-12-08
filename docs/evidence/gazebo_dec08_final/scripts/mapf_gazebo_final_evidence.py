#!/usr/bin/env python3
"""Non-destructive Gazebo evidence collector: does not run or retune any policy."""
from pathlib import Path
import argparse, csv, datetime, hashlib, json, re, shutil, subprocess

WORK=Path('/workspace/mapf_results')
REPO=Path('/workspace/MAPF_2026_ALPHAProject_2')
LABELS={'pure_cbs':'Pure CBS / 2 robots','global':'Global Hybrid DEV / 2 robots','selective':'Selective Hybrid P3F DEV / 3 robots'}

def read_json(p):
    try:return json.loads(p.read_text(encoding='utf-8')) if p and p.is_file() else None
    except Exception:return None

def newest(prefix):
    candidates=sorted((p for p in WORK.glob(prefix+'_*') if p.is_dir() and (p/'summary.json').exists()),key=lambda x:x.name,reverse=True)
    passing=[p for p in candidates if (read_json(p/'summary.json') or {}).get('outcome')=='PASS']
    return (passing[0] if passing else candidates[0] if candidates else None),len(passing),len(candidates)

def fmt(value):return '미측정' if value is None else str(value)

def rel(p):return str(p) if p else '미확인'

def copy(src,dst):
    if src and src.is_file():
        dst.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(src,dst)
        return True
    return False

def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()

def extract_frames(out,video):
    if not video or not video.is_file() or not shutil.which('ffmpeg') or not shutil.which('ffprobe'):return []
    try:
        p=subprocess.run(['ffprobe','-v','error','-show_entries','format=duration','-of','default=noprint_wrappers=1:nokey=1',str(video)],capture_output=True,text=True,timeout=12)
        length=float(p.stdout.strip())
        if length<=0:return []
        results=[]
        for tag,fraction in [('before',.07),('crossing',.35),('recovery',.67),('goal',.94)]:
            dst=out/f'{tag}.png'
            proc=subprocess.run(['ffmpeg','-y','-hide_banner','-loglevel','error','-ss',str(length*fraction),'-i',str(video),'-frames:v','1',str(dst)],timeout=40)
            if proc.returncode==0 and dst.is_file():results.append(dst.name)
        return results
    except Exception:return []

def find_mp4(key):
    keystr={'pure_cbs':'cbs','global':'global','selective':'selective'}[key]
    roots=[REPO,WORK,Path('/workspace')]
    files=[]
    for root in roots:
        if root.is_dir():
            try:files.extend([p for p in root.glob('*.mp4') if keystr in p.name.lower()])
            except Exception:pass
    return max(files,key=lambda p:p.stat().st_mtime) if files else None

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--output-root',type=Path,default=WORK/'evidence_final')
    a=ap.parse_args()
    dest=a.output_root/('gazebo_audit_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    dest.mkdir(parents=True,exist_ok=False)
    pure=read_json(REPO/'docs/evidence/mapf_gazebo_final/summary.json')
    details={}
    for key,prefix in [('global','hybrid_video'),('selective','selective_video')]:
        folder,pass_count,total=newest(prefix)
        details[key]={'folder':folder,'summary':read_json(folder/'summary.json') if folder else None,'pass_count':pass_count,'run_count':total}
    rows=[]
    report=['# Gazebo Final Audit — evidence only','', 'Source type: offline Python paths -> staged ROS2/Gazebo execution, NOT real-time IL/CBS.',
            'MAPF walls are not modeled as physical obstacles in the Gazebo open floor.',
            'Unknown measurements are labeled 미측정. Values are not inferred from video appearance.','']
    for key in ('pure_cbs','global','selective'):
        folder=details.get(key,{}).get('folder')
        d=details.get(key,{})
        summary=pure if key=='pure_cbs' else d.get('summary')
        trace=read_json(folder/('hybrid_trace.json' if key=='global' else 'selective_trace.json')) if folder else None
        targetdir=dest/key;targetdir.mkdir()
        if key=='pure_cbs':
            copy(REPO/'docs/evidence/mapf_gazebo_final/summary.json',targetdir/'summary.json')
            copy(REPO/'docs/evidence/mapf_gazebo_final/cbs_run.log',targetdir/'cbs_run.log')
        else:
            for name in ('summary.json','hybrid_trace.json','selective_trace.json','hybrid_generation.log','hybrid_gazebo_run.log','selective_gazebo_run.log','gazebo.log','replay.sh'):
                copy(folder/name if folder else None,targetdir/name)
        outcome=(summary or {}).get('outcome','미측정')
        success=(outcome=='PASS' or (key=='pure_cbs' and str(outcome).startswith('PASS:')))
        robots=(summary or {}).get('robots') or {}
        errs={robot:info.get('position_error_m') for robot,info in robots.items() if isinstance(info,dict)}
        contacts=(summary or {}).get('collision_monitor') or (summary or {}).get('contacts') or {}
        collision=contacts.get('robot_to_robot_contacts')
        trace_trigger=trace.get('first_trigger') if trace and key=='global' else None
        srs=trace.get('selective_records',[]) if trace and key=='selective' else []
        sel=srs[0] if srs else {}
        trigger=trace_trigger or (sel.get('trigger_t') if sel else None)
        cbs_calls=(len(trace.get('cbs_calls',[])) if trace and key=='global' else len(trace.get('runner_cbs_calls',[])) if trace and key=='selective' else None)
        moves=trace.get('action_sources',[]) if trace else []
        group=sel.get('executed_group') if sel else None
        outside=sel.get('outside_held') if sel else None
        trace_goals=trace.get('all_at_goal') if trace else None
        video=find_mp4(key)
        frames=extract_frames(targetdir,video)
        meta={'method':LABELS[key],'source':rel(folder) if folder else str(REPO/'docs/evidence/mapf_gazebo_final'),
              'outcome':outcome,'gazebo_pass':success,'position_errors_m':errs or None,
              'robot_to_robot_contacts':collision,'contact_packets':contacts.get('packets'),
              'python_all_at_goal':trace_goals,'trigger':trigger,'cbs_calls':cbs_calls,
              'cbs_group':group,'outside_group':outside,
              'il_steps':moves.count('IL') if moves else None,'cbs_steps':moves.count('CBS') if moves else None,
              'video':str(video) if video else None,'captured_frames':frames}
        (targetdir/'metrics.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
        rows.append(meta)
        report.extend([f'## {LABELS[key]}',f'- Gazebo PASS: {"확인" if success else "미확인/실패"} ({outcome})',
                       f'- Gazebo final odom errors (m): {fmt(errs or None)}',
                       f'- Robot-to-robot contacts: {fmt(collision)}; messages: {fmt(contacts.get("packets"))}',
                       f'- Python all at goal: {fmt(trace_goals)}',f'- Trigger: {fmt(trigger)}; CBS calls: {fmt(cbs_calls)}',
                       f'- Selected CBS group: {fmt(group)}; outside: {fmt(outside)}',
                       f'- IL steps: {fmt(meta["il_steps"])}; CBS steps: {fmt(meta["cbs_steps"])}',
                       f'- Source: {meta["source"]}',f'- Frames sampled from MP4 (illustrative, not evidence of collision): {", ".join(frames) if frames else "미추출"}',''])
    with (dest/'comparison.csv').open('w',newline='',encoding='utf-8-sig') as f:
        keys=('method','outcome','gazebo_pass','position_errors_m','robot_to_robot_contacts','contact_packets','python_all_at_goal','trigger','cbs_calls','cbs_group','outside_group','il_steps','cbs_steps','source','video')
        w=csv.DictWriter(f,fieldnames=keys,extrasaction='ignore');w.writeheader();w.writerows(rows)
    for name in ('mapf_final_contact_run.py','mapf_cbs_sync_runner.py','mapf_hybrid_gazebo_video.py','mapf_selective_gazebo_video.py','mapf_selective_gazebo_video_fixed.py'):
        copy(WORK/name,dest/'scripts'/name)
    report+=['## Provenance','GitHub code branch used earlier: feature/ina-ros2-gz-bridge; Pure CBS audit commit ba58683.',
             'Latest Adaptive policy is DIFFERENT: feature/ina-selective-adaptive-dev, frozen at 2da2533, final report 1cc8e1f.',
             'Adaptive Gazebo execution status: 미실행/미측정 until separately validated.',
             'All generated snapshots are copies; original experiment directories and logs were not modified.','']
    (dest/'README.md').write_text('\n'.join(report),encoding='utf-8')
    manifest=[]
    for p in sorted(dest.rglob('*')):
        if p.is_file() and p.name!='sha256_manifest.txt':manifest.append(f'{digest(p)}  {p.relative_to(dest)}')
    (dest/'sha256_manifest.txt').write_text('\n'.join(manifest)+'\n',encoding='utf-8')
    print('EVIDENCE DIR:',dest)
    for m in rows:print(m['method'],'| Gazebo pass:',m['gazebo_pass'],'| error:',fmt(m['position_errors_m']),'| contacts:',fmt(m['robot_to_robot_contacts']))
    print('README:',dest/'README.md')

if __name__=='__main__':main()
