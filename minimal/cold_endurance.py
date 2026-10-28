"""Execute serialized fresh cold starts, current course repetitions or declared idle endurance."""
from pathlib import Path
import argparse, json, pickle, subprocess, sys, time, urllib.request
import route_qualification as route
import route_endurance as pins


def passive_session(output):
    # Read only: no browser input, Enable, clock rewriting or authority generation.
    began=time.monotonic_ns()
    with urllib.request.urlopen('http://127.0.0.1:17890/session',timeout=.25) as response:raw=response.read(65537)
    pins.need(len(raw)<=65536,'bounded original bootstrap')
    row=dict(requested_ns=began,received_ns=time.monotonic_ns(),raw_utf8=raw.decode())
    route.write(output,row);return json.loads(row['raw_utf8'])['bootstrap']

def read_cold(runtime,candidate,minimal,*,seconds=10):
    """Stream every original physics row; constant space, independent of producer summary."""
    import numpy as np
    sys.path[:0]=[str(Path(candidate)/'src')]
    from teleop_v2.stream_recording import read_records
    from teleop_v2.body_physics_record import SCHEMA,decode
    runtime=Path(runtime);cfg=json.loads((Path(minimal)/'configuration.json').read_text());park=np.asarray(cfg['park_position'])
    checks=dict(starts_disabled=True,arms_camera_down=True,continuous_measured_rest=True,passive_no_force_or_pursuit=True,feedback_freshness=True,exact_advancing_intervals=True)
    count=steps=0;streams={};sessions=set();previous=None;first_ns=last_ns=None;first_sim=last_sim=None
    for serial,sid,raw in read_records(runtime/'originals'):
        count+=1;pins.need(serial==count,'original serial gap')
        if sid==0:
            descriptor=pickle.loads(raw);pins.need(descriptor['stream'] not in streams,'duplicate stream descriptor');streams[descriptor['stream']]=descriptor;continue
        pins.need(sid in streams,'original stream descriptor missing')
        if streams[sid]['metadata'].get('encoding')!=SCHEMA:continue
        row=decode(raw);steps+=1;now=row['original_ns'];sim=row['simulation_time_ns'];sessions.add(row['session'])
        if first_ns is None:first_ns,first_sim=now,sim
        if previous is not None:
            checks['exact_advancing_intervals'] &= row['physics_revision']==previous[0]+1 and sim==previous[1]+2_000_000 and now>previous[2]
            checks['feedback_freshness'] &= 0<now-previous[2]<=250_000_000
        previous=(row['physics_revision'],sim,now);last_ns,last_sim=now,sim
        flags=row['flags'];checks['starts_disabled'] &= not flags['operator_enabled'] and not flags['owner_support_enabled'] and row['operation']['phase'] in ('disabled','supported_hold')
        arrays=[row[k] for k in ('body_measured','wheel_measured','body_reference','wheel_reference','actuator_force','qpos','qvel','qacc')]
        pins.need(all(np.isfinite(a).all() for a in arrays),'nonfinite original cold state')
        checks['arms_camera_down'] &= bool(np.all(abs(row['body_measured'][0]-park)<=.002))
        checks['continuous_measured_rest'] &= bool(np.all(abs(row['qvel'])<=.002) and np.all(abs(row['qacc'])<=.20))
        # Passive references are recorded measured vectors, not executing
        # commands. Bind them exactly; small measured derivatives are judged
        # by the independent rest limits above.
        checks['passive_no_force_or_pursuit'] &= bool(np.all(row['actuator_force']==0) and np.array_equal(row['body_reference'],row['body_measured'][:3]) and np.array_equal(row['wheel_reference'],row['wheel_measured'][:3]) and all(a['mode']=='hold' and a['source'] is None and a['budget_ns'] is None for a in row['authority']))
    producer=json.loads((runtime/'originals/producer-result.json').read_text());writer=json.loads((runtime/'originals/writer-result.json').read_text())
    checks['complete_originals']=producer['dropped']==0 and producer['drained'] is True and writer['error'] is None and producer['offered']==producer['published']==producer['consumed']==producer['written']==writer['records']==writer['last_sequence']==count
    result=json.loads((runtime/'preview-result.json').read_text());ready=json.loads((runtime/'ready.json').read_text());owner=json.loads((runtime/'owner-start.json').read_text())
    checks['nonvacuous_originals']=steps>=100 and first_ns is not None and last_ns-first_ns>=max(0,seconds-1)*1_000_000_000
    checks['startup20s']=0<=ready['original_ns']-owner['at_ns']<=20_000_000_000
    checks['rgb_ready']=ready['starts_disabled'] is True and result['route']['counts']['rendered']>0 and result['route']['counts']['decoded']>0
    checks['no_unexplained_faults']=result['faults']==[] and result['rest_at_close'] is True and result['evidence_incomplete'] is False
    checks['fresh_session']=len(sessions)==1 and bool(next(iter(sessions),''))
    cleanup=route.cleanup_originals(runtime)
    checks={k:bool(v) for k,v in checks.items()}
    return dict(schema='minimal-cold-original-readback-v1',passed=all(checks.values()),checks=checks,records=count,physics_steps=steps,session_id=next(iter(sessions),'') if len(sessions)==1 else None,readiness_ns=ready['original_ns']-owner['at_ns'],original_window_ns=None if first_ns is None else [first_ns,last_ns],simulation_window_ns=None if first_sim is None else [first_sim,last_sim],owned_cleanup=cleanup,scope='Disabled passive current MuJoCo startup/rest/RGB originals only. No ordinary input or presented authority is generated; input200ms/presentation500ms remain unchanged and are not exercised by idle starts. Park pose tolerance2mrad; no geometric certification.',admission=False)

def run(a):
    if a.kind=='moving-endurance':
        pins.need(a.count==1 and a.seconds==180,'one continuous180s moving diagnostic');pins.need(bool(a.node),'moving diagnostic requires current browser')
        from moving_endurance import run as moving_run
        return moving_run(a)
    if a.retained_bytes is None:a.retained_bytes=(4 if a.kind=='cold' else 96 if a.kind=='repeat' else 64)*1024**2
    out=Path(a.output).absolute();out.mkdir(parents=True,exist_ok=False);minimal=Path(a.minimal).absolute();candidate=Path(a.candidate).absolute()
    pins.need(1<=a.count<=30,'count1..30');pins.need(10<=a.seconds<=1800,'finite seconds10..1800')
    if a.kind=='cold':pins.need(a.seconds==10,'cold start retains ten-second window')
    if a.kind=='repeat':pins.need(bool(a.node),'current browser repetition requires node')
    if a.kind=='idle-endurance':pins.need(a.count==1,'one continuous declared idle endurance')
    result=dict(schema='minimal-current-cold-endurance-execution-v1',kind=a.kind,declared_count=a.count,declared_seconds=a.seconds,admission=False,g4='Incomplete',cases=[],scope='Fresh passive cold starts, full current browser course repetitions, or continuous disabled idle endurance as explicitly selected; idle endurance supplies no moving endurance evidence.')
    sessions=set();epochs=set();scopes=set();processes=set();env=route.environment();identity=route.runtime_identity();route.write(out/'runtime-identity-before.json',identity)
    try:
        for i in range(a.count):
            case=out/('case-%02d'%(i+1));started=time.monotonic_ns()
            if a.kind=='repeat':
                cfg=argparse.Namespace(output=str(case),minimal=str(minimal),candidate=str(candidate),python=a.python,node=a.node,rtt=0,proxy=getattr(a,'proxy',None) or str(route.REVIEWED/'bounded_link_proxy_v1.py'),proxy_auditor=getattr(a,'proxy_auditor',None) or str(route.REVIEWED/'latency_runner_v1.py'),retained_bytes=a.retained_bytes,owner_cpu=a.owner_cpu)
                row=route.route_run(cfg);result['cases'].append(dict(case=str(case),passed=row['scoped_pass']));pins.need(row['scoped_pass'],'current full browser repetition failed');continue
            case.mkdir();storage=pins.storage_preflight(case,max(a.retained_bytes,route.COLD_RETAINED_CAP_BYTES));binding=route.source_binding(minimal,candidate,(a.python,__file__,route.__file__));route.write(case/'source-before.json',binding)
            owner=None;row=dict(case=str(case),started_ns=started,storage=storage,clock_domain='host-monotonic',host_boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip())
            try:
                with (case/'owner.log').open('x') as log:
                    owner=subprocess.Popen([a.python,'-B',str(minimal/'preview.py'),'--candidate',str(candidate),'--attended','--seconds',str(a.seconds),'--output',str(case/'runtime'),*route.owner_arguments(a)],env=env,stdout=log,stderr=subprocess.STDOUT)
                    route.wait_file(case/'runtime/ready.json',owner,20);bootstrap=passive_session(case/'bootstrap-original.json')
                    row['source_clock_epoch']=bootstrap['clock_epoch'];row['session_id']=bootstrap['stamp']['session_epoch']
                    start=json.loads((case/'runtime/owner-start.json').read_text());pid=start['owner_pid'];stat=(Path('/proc')/str(pid)/'stat').read_text();row['process']=dict(pid=pid,start_ticks=int(stat.rsplit(')',1)[1].split()[19]))
                    cmd=(Path('/proc')/str(pid)/'cmdline').read_bytes().split(b'\0');pins.need(b'--owner' in cmd and str((case/'runtime').resolve()).encode() in cmd,'original owned process identity')
                    row['returncode']=owner.wait(timeout=a.seconds+25)
                pins.need(row['returncode']==0,'finite owner failure')
                route.unchanged(binding);pins.need(route.runtime_identity()==identity,'dependency/interpreter drift');row['source_unchanged']=True
                row['readback']=read_cold(case/'runtime',candidate,minimal,seconds=a.seconds)
                service=json.loads((case/'runtime/service-command.json').read_text());row['scope_id']=service['scope_id']
                pins.need(row['session_id']==row['readback']['session_id'],'bootstrap/original session binding')
                pins.need(row['session_id'] not in sessions and row['source_clock_epoch'] not in epochs and row['scope_id'] not in scopes and (row['host_boot_id'],row['process']['pid'],row['process']['start_ticks']) not in processes,'reused process/session/source epoch')
                sessions.add(row['session_id']);epochs.add(row['source_clock_epoch']);scopes.add(row['scope_id']);processes.add((row['host_boot_id'],row['process']['pid'],row['process']['start_ticks']))
                row['passed']=row['readback']['passed'];pins.need(row['passed'],'independent cold original assertion failed')
            except BaseException as error:row['error']=repr(error);row['passed']=False
            finally:
                if owner is not None and owner.poll()is None:
                    try:row['stop_returncode']=route.stop_owner(case/'runtime',minimal);row['returncode']=owner.wait(timeout=20)
                    except BaseException as error:row['cleanup_error']=repr(error)
                row['finished_ns']=time.monotonic_ns();route.write(case/'case-result.json',row);result['cases'].append(row)
            pins.need(row['passed'],'case failed; originals retained')
        result['scoped_pass']=True
        result['g4']='Pass30 fresh cold original controls; separately declared moving repetitions/endurance still required' if a.kind=='cold' and a.count==30 else 'Incomplete: scoped '+a.kind+' controls passed'
    except BaseException as error:result['error']=repr(error);result['scoped_pass']=False
    route.write(out/'runner-result.json',result);return result

def audit_cold(campaigns,candidate,minimal):
    """Compose thirty serialized finite invocations by rereading every original."""
    rows=[];receipts=[];environment=None
    for campaign in campaigns:
        path=Path(campaign)/'runner-result.json';saved=json.loads(path.read_text());current=json.loads((Path(campaign)/'runtime-identity-before.json').read_text())
        if environment is None:environment=current
        pins.need(environment==current,'same exact dependencies/interpreter across cold starts')
        pins.need(saved['kind']=='cold' and saved['scoped_pass'] is True,'passing original cold execution required')
        rows.extend(saved['cases']);receipts.append(pins.reference(path))
    pins.need(len(rows)==30,'exactly30 fresh cold starts required')
    seen=[set() for _ in range(4)];prior=None;boot=None;binding=None;reports=[];case_receipts=[]
    for row in rows:
        pins.need(row['passed'] is True and row['returncode']==0 and row['source_unchanged'] is True and not row.get('cleanup_error'),'passing complete cold case')
        pins.need(row['started_ns']<row['finished_ns'] and (prior is None or row['started_ns']>=prior),'original serialized clock brackets');prior=row['finished_ns']
        if boot is None:boot=row['host_boot_id']
        pins.need(row['host_boot_id']==boot and row['clock_domain']=='host-monotonic','one original runner boot clock')
        values=(row['session_id'],row['source_clock_epoch'],(boot,row['process']['pid'],row['process']['start_ticks']),row['scope_id'])
        for value,observed in zip(values,seen):pins.need(bool(value) and value not in observed,'fresh process/session/source epoch/scope');observed.add(value)
        source=json.loads((Path(row['case'])/'source-before.json').read_text())
        if binding is None:binding=source;route.unchanged(binding)
        pins.need(source==binding,'same exact source/build/configuration across all cold starts')
        report=read_cold(Path(row['case'])/'runtime',candidate,minimal,seconds=10)
        pins.need(report['passed'] and report['session_id']==row['session_id'],'independent original cold reread')
        reports.append(report)
        case=Path(row['case']).resolve();source=case/'source-before.json'
        case_receipts.append(dict(case_directory=str(case),session_id=row['session_id'],
            source_clock_epoch=row['source_clock_epoch'],host_boot_id=row['host_boot_id'],
            process=row['process'],scope_id=row['scope_id'],source_manifest=pins.reference(source),
            case_result=pins.reference(case/'case-result.json'),
            preview_result=pins.reference(case/'runtime/preview-result.json'),
            readback_index=len(reports)-1))
    retained=[];logical=allocated=0;devices=set()
    cases=sorted({Path(row['case']).resolve() for row in rows})
    pins.need(len(cases)==30,'exact_30_retained_cold_case_directories_required')
    for case in cases:
        pins.need(case.is_dir() and not case.is_symlink(),'retained cold case directory required')
        for path in sorted(case.rglob('*')):
            if path.is_symlink():raise ValueError('cold evidence symlink forbidden')
            if not path.is_file():continue
            stat=path.stat();st=Path(path)
            pins.need(path.resolve().is_relative_to(case),'cold evidence path escaped case')
            logical+=stat.st_size;allocated+=getattr(stat,'st_blocks',0)*512;devices.add(stat.st_dev)
            retained.append(dict(path=str(st),logical_bytes=stat.st_size,
                allocated_bytes=getattr(stat,'st_blocks',0)*512,sha256=pins.digest(path)))
    pins.need(len(retained)>0 and len(devices)==1,'single-volume_measured_cold_originals_required')
    return dict(schema='minimal-current-thirty-cold-audit-v1',complete=True,count=30,
        execution_receipts=receipts,original_readbacks=reports,case_receipts=case_receipts,
        retained_storage=dict(case_count=len(rows),logical_bytes=logical,allocated_bytes=allocated,
            file_count=len(retained),device_id=next(iter(devices)),
            case_directories=[str(case) for case in cases],files=retained),
        admission=False,g4='Incomplete:30 fresh cold controls passed; separately declared repetitions and moving endurance remain')

def main():
    p=argparse.ArgumentParser(description=__doc__);s=p.add_subparsers(dest='mode',required=True);r=s.add_parser('run')
    for key in ('python','candidate','minimal','output'):r.add_argument('--'+key,required=True)
    r.add_argument('--proxy',help='Repeat-mode proxy path; defaults to the included reviewed helper');r.add_argument('--proxy-auditor',help='Repeat-mode auditor path; defaults to the included reviewed helper');r.add_argument('--owner-cpu',type=int);r.add_argument('--retained-bytes',type=int,default=None,help='Per-case declared retained compressed estimate; originals/reserve errors fail');r.add_argument('--kind',choices=('cold','repeat','idle-endurance','moving-endurance'),required=True);r.add_argument('--count',type=int,default=1);r.add_argument('--seconds',type=int,default=10);r.add_argument('--node')
    audit=s.add_parser('audit-cold');audit.add_argument('--campaigns',nargs='+',required=True);audit.add_argument('--candidate',required=True);audit.add_argument('--minimal',required=True);audit.add_argument('--output',required=True)
    a=p.parse_args()
    if a.mode=='audit-cold':result=audit_cold(a.campaigns,a.candidate,a.minimal);route.write(a.output,result);print(json.dumps(dict(complete=result['complete'],count=result['count'])));return 0
    result=run(a);print(json.dumps(result));return int(not result['scoped_pass'])
if __name__=='__main__':raise SystemExit(main())
