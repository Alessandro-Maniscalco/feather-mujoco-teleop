"""One finite180s moving diagnostic over the current browser/native RGB path."""
from pathlib import Path
import argparse,copy,gzip,json,math,subprocess,time
import route_qualification as route
import route_endurance as pins

DURATION=180
WINDOWS=[(i,i+30)for i in range(0,DURATION,30)]

def build_course(original):
    from qualification_course import validate
    validate(original);course=copy.deepcopy(original);samples=[]
    for i in range(DURATION*60+1):
        t=i/60;source=i if i<=120 else 120+(i-120)%600
        row=copy.deepcopy(original['samples'][source]);phase=t%20
        row.update(time_s=t,phase='moving',left_stick=[.65 if 11<=phase<13 else -.65 if 15<=phase<17 else 0.,-.65 if .5<=phase<4 else .65 if 6<=phase<9.5 else 0.],right_stick=[0.,-.7 if 1<=phase<5 else .7 if 8<=phase<12 else 0.],x=any(a<=t<a+.1 for a in (6,13,21)),head_yaw_rad=.24*math.sin(t),head_pitch_rad=.15*math.sin(.7*t))
        samples.append(row)
    course.update(schema='minimal-moving-endurance-course-v1',duration_s=DURATION,samples=samples,held_goal_begin_s=None,windows_s=WINDOWS,scope='Prospective180s continuous moving MuJoCo diagnostic only; historical2h/100grabs per arm/50recoveries G4 remains incomplete.',resource_bounds=dict(max_processes=64,max_threads=512,max_rss_bytes=3*1024**3,period_s=1),source_pattern='Initial2s acquisition-compatible ramp then the existing feasible2..12s arm family repeated continuously;20s balanced base/lift cycles; original three X edges.')
    return course

def validate_course(course):
    pins.need(course.get('schema')=='minimal-moving-endurance-course-v1' and course.get('duration_s')==180 and course.get('source_hz')==60 and tuple(map(tuple,course.get('windows_s',())))==tuple(WINDOWS),'exact180s predeclared moving windows')
    rows=course['samples'];pins.need(len(rows)==10801 and all(abs(r['time_s']-i/60)<1e-12 for i,r in enumerate(rows)),'complete180s60Hz source')
    pins.need(all(r['l3'] is False and r['r3'] is False and r['phase']=='moving' for r in rows),'direct continuous moving source')
    for r in rows:
        for side in ('left','right'):
            g=r['goals'][side];values=g['position']+g['orientation'];pins.need(len(g['position'])==3 and len(g['orientation'])==4 and all(math.isfinite(x)for x in values) and abs(sum(x*x for x in g['orientation'])-1)<1e-6,'finite unit source goals')
    return True

def adapt_browser(original,output,candidate=None):
    raw=Path(original).read_text();replacements=[("course.schema!=='minimal-qualification-course-v1'||course.duration_s!==32||course.source_hz!==60||course.samples.length!==1921","course.schema!=='minimal-moving-endurance-course-v1'||course.duration_s!==180||course.source_hz!==60||course.samples.length!==10801"),("Math.min(32,Number(source-p.start)/1e9)","Math.min(180,Number(source-p.start)/1e9)"),("Math.min(1919,Math.floor(t*60))","Math.min(10799,Math.floor(t*60))"),("await pump(32000)","await pump(180000)"),("written>64*1024**2","written>256*1024**2")]
    for before,after in replacements:pins.need(raw.count(before)==1,'exact original browser anchor: '+before);raw=raw.replace(before,after,1)
    with Path(output).open('x')as f:f.write(raw)
    helper=route.relocate_browser_helper(original,output,candidate)
    return dict(original=pins.reference(original),generated=pins.reference(output),park_readiness=helper,replacements=replacements,semantics='Only declared course length and bounded browser retention change; original timestamps/control/acquisition/release/park/Stop/cleanup stay intact.')

def resource_snapshot(seeds, *, proc_root=None):
    """Bounded sampled descendant observations, never an atomic Linux census.

    Child lists belong to tasks, so inspect every observed task of each reached
    process. Unavailable live fields or changed identities are incomplete; the
    existing runner persists the bounded partial sample in its error receipt.
    ``proc_root`` permits isolated fake-filesystem checks without a live probe.
    """
    import os
    class Gone(Exception):pass
    root=Path('/proc') if proc_root is None else Path(proc_root)
    started=time.monotonic_ns();rows=[];pending=[];discovered=set();identities=set()
    observed_tasks=0;churn=[];process_ticks={};task_ticks={};states={};stat_threads={}

    def snapshot(error=None):
        result=dict(original_ns=time.monotonic_ns(),collection_started_ns=started,
            processes=rows.copy(),count=len(rows),threads=sum(r['threads'] for r in rows),
            rss_bytes=sum(r['rss_bytes'] for r in rows),observed_tasks=observed_tasks,
            churn=churn.copy(),scope='bounded_all_task_children_sample_non_atomic')
        if error is not None:result['observation_error']=error
        return result

    def incomplete(stage,pid=None,tid=None,reason=None,**identity):
        error=dict(stage=stage)
        if pid is not None:error['pid']=pid
        if tid is not None:error['tid']=tid
        if reason is not None:error['reason']=reason
        error.update(identity)
        sample=snapshot(error)
        failure=ValueError('resource_observation_incomplete:'+json.dumps(sample,separators=(',',':')))
        failure.sample=sample
        raise failure

    def record_churn(stage,pid,tid,kind,state=None):
        item=dict(stage=stage,pid=pid,start_ticks=process_ticks.get(pid),
            kind=kind,observed_ns=time.monotonic_ns())
        if tid is not None:item.update(tid=tid,task_start_ticks=task_ticks.get((pid,tid)))
        if state is not None:
            item['state']=state
            if tid is None:item['stat_threads']=stat_threads[(pid,tid)]
        if len(churn)>=576:incomplete('churn_bound',pid,tid,'maximum_576')
        churn.append(item)

    def exited(stage,pid,tid=None):
        state=states.get((pid,tid))
        if state not in ('Z','X','x'):return False
        # A zombie leader can coexist with live group threads. The same stat
        # original must report one thread before omitting the whole process.
        if tid is None and stat_threads[(pid,tid)]!=1:return False
        record_churn(stage,pid,tid,'process_state_exited' if tid is None else 'task_state_exited',state)
        return True

    def vanished(stage,pid,tid=None):
        # ENOENT for the directory proves observed exit; a missing file alone does not.
        paths=[(root/str(pid),'process_path_gone')]
        if tid is not None:paths.append((root/str(pid)/'task'/str(tid),'task_path_gone'))
        for path,kind in paths:
            try:path.stat()
            except FileNotFoundError:
                record_churn(stage,pid,tid,kind)
                raise Gone(kind)
            except OSError as error:incomplete(stage,pid,tid,type(error).__name__)
        incomplete(stage,pid,tid,'missing_file_in_present_directory')

    def read(path,limit,stage,pid,tid=None):
        try:
            with path.open('r',encoding='utf-8') as stream:value=stream.read(limit+1)
        except FileNotFoundError:vanished(stage,pid,tid)
        except (OSError,UnicodeError) as error:
            incomplete(stage,pid,tid,type(error).__name__)
        if len(value)>limit:incomplete(stage,pid,tid,'field_size_bound')
        return value

    def positive(value,stage,pid,tid=None):
        if not isinstance(value,str) or len(value)>20 or not value.isascii() or not value.isdecimal() or not 0<int(value)<2**64:
            incomplete(stage,pid,tid,'positive_integer_required')
        return int(value)

    def start_ticks(path,pid,tid=None):
        expected=pid if tid is None else tid
        raw=read(path,8192,'stat',pid,tid)
        try:
            head,tail=raw.rsplit(')',1);fields=tail.split()
            actual=positive(head.split(' ',1)[0],'stat_pid',pid,tid)
            ticks=positive(fields[19],'stat_start_ticks',pid,tid)
        except (IndexError,ValueError) as error:
            if hasattr(error,'sample'):raise
            incomplete('stat',pid,tid,'malformed_stat')
        if actual!=expected:incomplete('stat_pid',pid,tid,'identity_mismatch')
        states[(pid,tid)]=fields[0]
        stat_threads[(pid,tid)]=positive(fields[17],'stat_threads',pid,tid)
        return ticks

    def discover(pid):
        if type(pid) is not int or not 0<pid<2**31:incomplete('process_id',reason='positive_integer_required')
        if pid not in discovered:
            if len(discovered)>=64:incomplete('process_bound',pid,reason='maximum_64')
            discovered.add(pid);pending.append(pid)

    for index,pid in enumerate(seeds):
        if index>=64:incomplete('seed_bound',reason='maximum_64')
        discover(pid)
    if not pending:incomplete('seeds',reason='nonempty_required')
    while pending:
        pid=pending.pop();base=root/str(pid)
        try:
            before=start_ticks(base/'stat',pid);process_ticks[pid]=before
            if exited('stat',pid):continue
            raw=read(base/'status',65536,'status',pid)
            values={}
            for line in raw.splitlines():
                key,separator,value=line.partition(':')
                if key in ('Pid','Tgid','VmRSS','Threads','State'):
                    if not separator or key in values:incomplete('status',pid,reason='duplicate_or_malformed_field')
                    values[key]=value.strip()
            status_state=values.get('State','').split()
            if 'VmRSS' not in values or (status_state and status_state[0] in ('Z','X','x')):
                after=start_ticks(base/'stat',pid)
                if after!=before:incomplete('process_identity',pid,reason='start_ticks_changed',
                    before_ticks=before,after_ticks=after)
                if exited('status',pid):continue
                if status_state and status_state[0] in ('Z','X','x'):
                    incomplete('status_state',pid,reason='unproved_exit')
            for key in ('Pid','Tgid','VmRSS','Threads'):
                if key not in values:incomplete('status',pid,reason='missing_'+key)
            if positive(values['Pid'],'status_pid',pid)!=pid or positive(values['Tgid'],'status_tgid',pid)!=pid:
                incomplete('status',pid,reason='process_leader_identity_required')
            threads=positive(values['Threads'],'status_threads',pid)
            rss=values['VmRSS'].split()
            if len(rss)!=2 or rss[1]!='kB' or len(rss[0])>20 or not rss[0].isascii() or not rss[0].isdecimal():
                incomplete('status_rss',pid,reason='nonnegative_kB_required')
            rss_bytes=int(rss[0])*1024
            children=set();tasks=set()
            try:
                with os.scandir(base/'task') as entries:
                    for entry in entries:
                        tid=positive(entry.name,'task_id',pid)
                        if tid in tasks:continue
                        if observed_tasks>=512:incomplete('task_bound',pid,tid,'maximum_512')
                        tasks.add(tid);observed_tasks+=1;task=base/'task'/str(tid)
                        try:
                            task_before=start_ticks(task/'stat',pid,tid);task_ticks[(pid,tid)]=task_before
                            if exited('stat',pid,tid):continue
                            child_text=read(task/'children',16384,'children',pid,tid)
                            child_ids=child_text.split()
                            if len(child_ids)>64:incomplete('children_bound',pid,tid,'maximum_64')
                            task_children={positive(value,'child_id',pid,tid) for value in child_ids}
                            task_after=start_ticks(task/'stat',pid,tid)
                            if task_after!=task_before:
                                incomplete('task_identity',pid,tid,'start_ticks_changed',
                                    before_ticks=task_before,after_ticks=task_after)
                            if exited('task_close',pid,tid):continue
                            children.update(task_children)
                            if len(children)>64:incomplete('process_bound',pid,tid,'maximum_64')
                        except Gone as error:
                            if str(error)=='process_path_gone':raise
            except FileNotFoundError:vanished('task_list',pid)
            except OSError as error:incomplete('task_list',pid,reason=type(error).__name__)
            if not tasks:incomplete('task_list',pid,reason='empty_live_task_list')
            after=start_ticks(base/'stat',pid)
            if after!=before:
                incomplete('process_identity',pid,reason='start_ticks_changed',
                    before_ticks=before,after_ticks=after)
            if exited('process_close',pid):continue
            identity=(pid,before)
            if identity in identities:incomplete('process_identity',pid,reason='duplicate_lifetime')
            identities.add(identity)
            rows.append(dict(pid=pid,start_ticks=before,rss_bytes=rss_bytes,threads=threads))
            if sum(r['threads'] for r in rows)>512:incomplete('thread_bound',pid,reason='maximum_512')
            for child in sorted(children):discover(child)
        except Gone:continue
    return snapshot()

def run(a):
    out=Path(a.output).absolute();out.mkdir(parents=True,exist_ok=False);minimal=Path(a.minimal).absolute();candidate=Path(a.candidate).absolute();env=route.environment();started=time.monotonic_ns();owner=browser=None;logs=[];binding=None
    result=dict(schema='minimal-moving-endurance-execution-v1',started_ns=started,admission=False,g4='Incomplete:180s diagnostic does not replace2h/100grabs per arm/50recoveries',scope='Synthetic source over actual native RGB/browser/MuJoCo. No Quest, optical or WAN evidence.')
    try:
        retention=out/'retention.json';route.write(retention,pins.moving_retention());budget=pins.load_moving_retention(retention,pins.digest(retention),session_seconds=240);result['storage']=pins.storage_preflight(out,pins.moving_storage_bytes(budget));result['retention']=pins.reference(retention)
        # Fail before launch if root has not integrated the explicit pinned hook.
        text=(minimal/'preview.py').read_text();pins.need('--qualification-retention' in text and '--qualification-retention-sha256' in text,'root preview retention hook required')
        binding=route.source_binding(minimal,candidate,(a.python,a.node,__file__));route.write(out/'source-before.json',binding);identity=route.runtime_identity();route.write(out/'runtime-identity-before.json',identity)
        with (out/'course.log').open('x')as log:subprocess.run([a.python,'-B',str(minimal/'qualification_course.py'),'--candidate',str(candidate),'--output',str(out/'course32.json')],env=env,stdout=log,stderr=subprocess.STDOUT,timeout=15,check=True)
        course=build_course(json.loads((out/'course32.json').read_text()));validate_course(course);route.write(out/'course.json',course);adapter=adapt_browser(minimal/'qualification_browser.mjs',out/'endurance-browser.mjs',candidate);route.verify_browser_binding(adapter,binding);route.write(out/'browser-binding.json',adapter)
        def launch(argv,name):
            f=(out/(name+'.log')).open('x');logs.append(f);return subprocess.Popen(argv,env=env,stdout=f,stderr=subprocess.STDOUT)
        owner=launch([a.python,'-B',str(minimal/'preview.py'),'--candidate',str(candidate),'--attended','--record-qualification','--course',str(out/'course.json'),'--seconds','240','--qualification-retention',str(retention),'--qualification-retention-sha256',pins.digest(retention),'--output',str(out/'runtime'),*route.owner_arguments(a)],'owner')
        route.wait_file(out/'runtime/ready.json',owner,20)
        browser=launch([a.node,str(out/'endurance-browser.mjs'),str(out/'browser'),str(out/'course.json')],'browser')
        owner_start=json.loads((out/'runtime/owner-start.json').read_text());deadline=time.monotonic()+235;observations=0
        with gzip.open(out/'resources.jsonl.gz','xt',compresslevel=1)as resources:
            while browser.poll()is None:
                pins.need(time.monotonic()<deadline,'finite browser235s');sample=resource_snapshot((owner_start['owner_pid'],browser.pid));resources.write(json.dumps(sample,separators=(',',':'))+'\n');observations+=1;pins.need(observations<=236,'bounded resource history');time.sleep(1)
        result['browser_returncode']=browser.returncode;result['resources']=pins.reference(out/'resources.jsonl.gz')
    except BaseException as error:result['error']=repr(error)
    finally:
        result['browser_cleanup']=route.terminate(browser)
        if owner is not None:
            try:
                if owner.poll()is None:result['stop_returncode']=route.stop_owner(out/'runtime',minimal)
                result['owner_returncode']=owner.wait(timeout=20)
            except BaseException as error:result['owner_cleanup_error']=repr(error)
        for f in logs:f.close()
        try:
            pins.need(binding is not None,'source manifest missing');route.unchanged(binding);pins.need(route.runtime_identity()==identity,'dependency identity changed');route.verify_browser_binding(adapter,binding);pins.verify(result['retention']);result['cleanup']=route.cleanup_originals(out/'runtime')
            pins.need(result.get('browser_returncode')==result.get('owner_returncode')==0 and not result.get('error') and not result.get('owner_cleanup_error'),'actual execution incomplete')
            with (out/'readback.log').open('x')as log:code=subprocess.run([a.python,'-B',str(minimal/'read_endurance.py'),str(out/'runtime'),'--candidate',str(candidate),'--course',str(out/'course.json'),'--browser',str(out/'browser'),'--output',str(out/'readback.json')],env=env,stdout=log,stderr=subprocess.STDOUT,timeout=120,check=False).returncode
            result['reader_returncode']=code;result['scoped_pass']=code==0
        except BaseException as error:result['readback_error']=repr(error);result['scoped_pass']=False
        result['finished_ns']=time.monotonic_ns();result['wall_s']=(result['finished_ns']-started)/1e9;route.write(out/'runner-result.json',result)
    return result

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('python','candidate','minimal','node','output'):p.add_argument('--'+name,required=True)
    p.add_argument('--owner-cpu',type=int);a=p.parse_args();result=run(a);print(json.dumps(result));return int(not result['scoped_pass'])
if __name__=='__main__':raise SystemExit(main())
