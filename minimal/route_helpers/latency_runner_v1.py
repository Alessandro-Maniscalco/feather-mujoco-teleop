"""Post-G1 application-stream experiment; originals and authority gates unchanged."""
import argparse,copy,hashlib,importlib.util,json,os,signal,subprocess,sys,time,tempfile
from pathlib import Path

def need(ok,why):
    if not ok:raise ValueError(why)
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def ref(p):return dict(path=str(Path(p).absolute()),sha256=sha(p))
def regular(p):return Path(p).is_absolute()and Path(p).is_file()and not any(x.is_symlink()for x in (Path(p),*Path(p).parents))
def load(r):
    need(set(r)=={'path','sha256'}and regular(r['path']),'exact regular reference');raw=Path(r['path']).read_bytes();need(hashlib.sha256(raw).hexdigest()==r['sha256'],'changed pinned file');return json.loads(raw)
def pins(files):
    need(bool(files)and all(regular(p)and sha(p)==h for p,h in files.items()),'changed/missing input pins')
def write(p,value):
    with Path(p).open('x')as f:json.dump(value,f,indent=2,allow_nan=False);f.write('\n')
def module(r,name):
    need(regular(r['path'])and sha(r['path'])==r['sha256'],'selected helper bytes')
    spec=importlib.util.spec_from_file_location(name,r['path']);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m

def verify_gate(gate_ref):
    gate=load(gate_ref);g=gate['g1'];capsule=load(g['capsule']);decision=load(g['root_decision']);saved=load(capsule['audit']);consumed=gate['consumption']
    need(capsule['schema']=='short-g1-review-capsule-v1'and capsule['admission']is False and decision['schema']=='root-short-g1-admission-v1'and decision['approved']is True and decision['capsule']==g['capsule'],'exact G1 root admission')
    need(capsule['identity']==decision['identity']==g['identity']==consumed['identity'],'exact admitted four-part identity')
    need(capsule['auditor']==g['auditor']and consumed['schema']=='short-g1-consumer-selection-v1'and consumed['capsule']==g['capsule']and consumed['root_decision']==g['root_decision']and consumed['evidence_verified']is True and consumed['launch_authority']is False,'exact consumed G1 selection')
    need(saved['complete']is True and saved['status']=='Verified'and saved['eligible_for_root_review']is True and saved['admission']is False and saved['identity']==g['identity']and saved['verified_files']==capsule['evidence'],'complete original G1 audit')
    pins(capsule['evidence']);pins(gate['verified_files']);return gate

def consume(g1,output,consumer=None):
    pins(g1['helper_files']);auditor=module(g1['auditor'],'route_g1_auditor')if consumer is None else None
    previous=list(sys.path)
    try:
        sys.path[:0]=list(dict.fromkeys(str(Path(n).parent)for n in g1['helper_files']))
        result=(auditor.consume if consumer is None else consumer)(g1['capsule'],g1['root_decision'],g1['identity'])
    finally:sys.path[:]=previous
    capsule=load(g1['capsule']);files=dict(capsule['evidence']);files.update(g1['helper_files'])
    for r in (g1['capsule'],g1['root_decision'],g1['auditor'],capsule['audit']):files[r['path']]=r['sha256']
    write(output,dict(schema='post-g1-route-prerequisite-v1',g1=g1,consumption=result,verified_files=files,authority='Trusted root-selected evidence references; no cryptographic execution or motion authority.'))
    r=ref(output);verify_gate(r);return r

def profile(configuration,proxy):
    c=load(configuration);m=module(proxy,'reviewed_link_proxy');m.validate(c);need(c==m.profile(c['added_rtt_ms']),'exact reviewed profile');return c

def prepare(trial,tools,configuration,gate_ref):
    gate=verify_gate(gate_ref);trial=Path(trial).absolute();need(trial.is_dir()and all(not(trial/n).exists()for n in ('runtime','lifetime','invoker-result.json','startup-witness-v1.json','link-route-v1.json')),'fresh unexecuted trial')
    plan=json.loads((trial/'short-run-plan.json').read_text());need(plan['kind']=='baseline'and plan['case_id']=='whole-body-motion'and plan['motion_seconds']==32 and plan['identity']==gate['g1']['identity'],'admitted unchanged32s baseline')
    pins(plan['files']);oldargs=plan['live_simulation']['argv'];original_live=dict(path=oldargs[2],sha256=plan['files'][oldargs[2]])
    need(Path(original_live['path']).name=='short_launch.py','original live adapter')
    recipe_path=oldargs[oldargs.index('--recipe')+1];recipe=json.loads(Path(recipe_path).read_text());need(recipe['short_g1']['kind']=='baseline'and recipe['ready_wait_s']==15 and recipe['postprocess']==[],'unchanged live policy')
    c=profile(configuration,tools['proxy']);original=Path(recipe['probe_argv'][1]);need(original.name=='body_app_short_g1_probe_v1.mjs'and original.parent==Path(original_live['path']).parent,'P8 original baseline probe')
    adapter=module(tools['probe_adapter'],'reviewed_probe_adapter');binding=adapter.prepare(original,recipe['files'][str(original)],c['listen_host'],c['listen_port'],trial/'impaired-probe')
    extras={str(Path(__file__).absolute()):sha(__file__),gate_ref['path']:gate_ref['sha256'],configuration['path']:configuration['sha256']}
    for r in (tools['proxy'],tools['probe_adapter'],original_live,binding['generated']):extras[r['path']]=r['sha256']
    extras.update(binding['dependencies']);extras[str(trial/'impaired-probe/BINDING.json')]=sha(trial/'impaired-probe/BINDING.json')
    route=trial/'link-route-v1.json';write(route,dict(schema='post-g1-link-route-v1',gate=gate_ref,identity=plan['identity'],proxy=tools['proxy'],configuration=configuration,generated_probe=binding,original_live=original_live,files=extras.copy(),trial=str(trial),proxy_output=str(trial/'link-proxy'),scope='All browser HTTP streams/static/startup through loopback SOCKS; native internal LiveKit local; no WAN/TCP/packet/geographic claim.'))
    extras[str(route)]=sha(route)
    archive=trial/'source-inputs/link-route-v1';archive.mkdir()
    for n,h in list(extras.items()):
        # Unique numbered archive names avoid two different BINDING.json leaves.
        target=archive/(str(len(list(archive.iterdir())))+'-'+Path(n).name);target.write_bytes(Path(n).read_bytes());extras[str(target)]=h
    recipe['probe_argv'][1]=binding['generated']['path'];recipe['files'].update(extras);newrecipe=trial/'link-live-recipe-v1.json';write(newrecipe,recipe);extras[str(newrecipe)]=sha(newrecipe)
    ip=trial/'input-pins.json';input_pins=json.loads(ip.read_text());input_pins['files'].update(extras);ip.write_text(json.dumps(input_pins,indent=2)+'\n');extras[str(ip)]=sha(ip)
    ap=trial/'short-analysis-plan.json';analysis=json.loads(ap.read_text());analysis['files'].update(extras);analysis['batch']['input_files'].update(extras);newanalysis=trial/'link-analysis-plan-v1.json';write(newanalysis,analysis);extras[str(newanalysis)]=sha(newanalysis)
    args=copy.deepcopy(oldargs);args[args.index('--recipe')+1]=str(newrecipe);args[args.index('--recipe-sha256')+1]=sha(newrecipe)
    wrapper=str(Path(__file__).absolute());plan['live_simulation']['argv']=[args[0],'-B',wrapper,'live','--route',str(route),'--route-sha256',sha(route),'--',*args[3:]];plan['live_simulation']['entrypoint']=wrapper
    argv=plan['analysis']['argv'];argv[argv.index('--plan')+1]=str(newanalysis);argv[argv.index('--plan-sha256')+1]=sha(newanalysis)
    plan['files'].update(extras);target=trial/'link-run-plan-v1.json';write(target,plan);return dict(plan=ref(target),route=ref(route),profile=configuration,added_rtt_ms=c['added_rtt_ms'])

class Backend:
    clock=staticmethod(time.monotonic);sleep=staticmethod(time.sleep);popen=staticmethod(subprocess.Popen)

def stop(process,grace=3):
    forced=False
    if process.poll()is None:
        process.terminate()
        try:process.wait(timeout=grace)
        except subprocess.TimeoutExpired:forced=True;process.kill();process.wait(timeout=1)
    return dict(exit=process.poll(),forced=forced)

def audit_reservations(report,c):
    def integer(value):return type(value)is int and value>=0
    terminal=('remaining_reserved_bytes','remaining_credit_tokens','remaining_credit_waiters')
    need(all(integer(report.get(k))and report[k]==0 for k in terminal),'complete reservation release')
    high=report.get('max_global_reserved_bytes')
    need(integer(high)and report['max_global_pending_bytes']<=high<=c['global_queue_bytes'],'bounded global reservations')
    for connection in report['connections']:
        for state in connection['streams'].values():
            rb=state.get('max_reserved_bytes');rc=state.get('max_reserved_chunks')
            need(integer(rb)and state['max_pending_bytes']<=rb<=c['queue_bytes'],'bounded direction reservations')
            need(integer(rc)and state['max_pending_chunks']<=rc<=c['queue_chunks'],'bounded direction reservation tokens')


def audit_proxy(output,c):
    output=Path(output);report=json.loads((output/'RESULT.json').read_text())
    need(report['configuration']==c and report['cleanup_complete']is True and report['failure']is None and report['evidence_error']is None and report['remaining_tasks']==report['remaining_pending_bytes']==0 and report['evidence_writer_closed']is True and report['socket_close_timeouts']==0,'clean proxy terminal receipt')
    audit_reservations(report,c)
    for name in ('events.jsonl','wire.bin'):need(sha(output/name)==report[name+'_sha256'],'proxy original evidence hash')
    wire=(output/'wire.bin').read_bytes();rows=[json.loads(line)for line in(output/'events.jsonl').read_text().splitlines()];need(len(rows)==report['evidence_records'] and len(wire)==report['archived_bytes'],'complete proxy archive')
    offset=0;rx={};begun={};done={};last=-1;rx_stream={};done_stream={};rx_offsets={};tx_offsets={};seen=set()
    for i,row in enumerate(rows):
        need(row['index']==i and type(row['observed_ns'])is int and row['observed_ns']>=last,'proxy original event order');last=row['observed_ns'];kind=row['kind']
        need(kind in ('connected','closed','receive','write_begin','write_complete'),'proxy event kind')
        if kind not in ('receive','write_begin','write_complete'):continue
        token=(row['connection'],row['direction'],row['stream_offset']);stream=token[:2];need(row['direction']in ('operator_to_robot','robot_to_operator'),'proxy direction')
        need(row['scheduled_ns']==row['received_ns']+c['added_rtt_ms']*500000,'original scheduled delay')
        if kind=='receive':
            need(token not in rx and row['archive_offset']==offset and 0<row['bytes']<=c['chunk_bytes'],'proxy exact archived offsets')
            data=wire[offset:offset+row['bytes']];need(len(data)==row['bytes']and hashlib.sha256(data).hexdigest()==row['sha256'],'proxy exact wire bytes')
            need(row['stream_offset']==rx_offsets.get(stream,0),'ordered received stream');rx_offsets[stream]=row['stream_offset']+row['bytes'];rx_stream.setdefault(stream,[]).append(row);rx[token]=row;offset+=row['bytes']
            need(0<=row['pending_bytes']<=c['queue_bytes']and 0<=row['global_pending_bytes']<=c['global_queue_bytes'],'proxy queue bounds')
        else:
            need(token in rx and all(row[k]==rx[token][k]for k in ('bytes','sha256','received_ns','scheduled_ns')),'same original delayed payload')
            need(row['write_started_ns']>=row['scheduled_ns'],'no early stream delivery')
            if kind=='write_begin':need(token not in begun,'duplicate proxy write');begun[token]=row
            else:
                need(token in begun and token not in done and row['write_started_ns']==begun[token]['write_started_ns']and row['write_completed_ns']>=row['write_started_ns'],'exact ordered write completion');done[token]=row
                need(row['stream_offset']==tx_offsets.get(stream,0),'ordered completed stream');tx_offsets[stream]=row['stream_offset']+row['bytes'];done_stream.setdefault(stream,[]).append(row)
    need(offset==len(wire)and report['max_global_pending_bytes']<=c['global_queue_bytes'],'full bounded proxy byte archive')
    unknown=0;timings=[]
    for connection in report['connections']:
        for direction,state in connection['streams'].items():
            stream=(connection['connection'],direction);received=rx_stream.get(stream,[]);completed=done_stream.get(stream,[]);need(stream not in seen,'unique terminal streams');seen.add(stream)
            rb=b''.join(wire[v['archive_offset']:v['archive_offset']+v['bytes']]for v in received);by_offset={v['stream_offset']:v for v in received};tb=b''.join(wire[by_offset[v['stream_offset']]['archive_offset']:by_offset[v['stream_offset']]['archive_offset']+v['bytes']]for v in completed)
            need(state['received_bytes']==len(rb)and state['write_completed_bytes']==len(tb)and state['received_sha256']==hashlib.sha256(rb).hexdigest()and state['write_completed_sha256']==hashlib.sha256(tb).hexdigest(),'proxy terminal stream identity')
            need(state['not_confirmed_write_bytes']==len(rb)-len(tb)>=0 and state['max_pending_bytes']<=c['queue_bytes']and state['max_pending_chunks']<=c['queue_chunks'],'bounded explicit unknown delivery')
            unknown+=state['not_confirmed_write_bytes'];timings.extend(v['write_started_ns']-v['received_ns']for v in completed)
    need(set(rx_stream)<=seen,'all archived streams terminally accounted')
    directions=('operator_to_robot','robot_to_operator')
    completed_by_direction={d:sum(v['bytes']for k,v in done.items()if k[1]==d)for d in directions}
    need(all(completed_by_direction[d]>0 for d in directions),'observed bidirectional completed route traffic')
    need(any(all((cid,d)in done_stream and done_stream[cid,d]for d in directions)for cid in {k[0]for k in done_stream}),'same connection bidirectional route use')
    return dict(configured_added_rtt_ms=c['added_rtt_ms'],completed_bytes_by_direction=completed_by_direction,completed_chunks=len(timings),minimum_read_to_write_ns=min(timings)if timings else None,maximum_read_to_write_ns=max(timings)if timings else None,delivery_unknown_bytes=unknown,max_global_pending_bytes=report['max_global_pending_bytes'],scope='Local write/drain only, not remote receipt; aborted teardown bytes explicitly delivery unknown. No bandwidth cap or WAN/clock claim.')


def ready(value,c):
    need(value['schema']=='owned-link-ready-v1'and all(value[k]==c[k]for k in ('listen_host','listen_port','upstream_host','upstream_port'))and value['configured_added_rtt_ms']==c['added_rtt_ms']and value['application_one_way_delay_ns']==c['added_rtt_ms']*500000,'exact proxy readiness')

def graceful_service(route,tail,deadline,b,run=subprocess.run):
    """Request the exact original service's normal TERM, before launcher kill."""
    trial=Path(route['trial']);receipt=trial/'lifetime/service-command.json'
    if not receipt.is_file():return dict(requested=False,scope='No original service receipt')
    need(tail.count('--original-launcher')==tail.count('--original-launcher-sha256')==1,'exact original service helper arguments')
    entry=Path(tail[tail.index('--original-launcher')+1]);digest=tail[tail.index('--original-launcher-sha256')+1]
    need(entry.parent==Path(route['original_live']['path']).parent and entry.name=='launch_prepared_role_v1.py'and regular(entry)and sha(entry)==digest,'exact original P8 service helper')
    # A fresh interpreter preserves P8-first imports and its own receipt validation.
    code="import sys;sys.path.insert(0,sys.argv[1]);import short_launch;original=short_launch.load_original(sys.argv[2]);original.owned_unit(sys.argv[3]);original.Backend().signal(sys.argv[3],'terminate')"
    command=json.loads(receipt.read_text());token=command.get('scope_id');need(type(token)is str and len(token)==32 and all(c in '0123456789abcdef'for c in token)and command.get('unit')=='teleop-v2-owner-'+token+'.service','exact owned service receipt')
    done=trial/'lifetime/manager-cleanup.json'
    def complete():
        if not done.is_file():return False
        try:value=json.loads(done.read_text())
        except json.JSONDecodeError:return False
        need(value.get('scope_id')==token and value.get('shared_cleanup_complete')is True and value.get('errors')==[]and value.get('exit_status')=='0','original managed teardown proof');return True
    def wait_complete(end):
        while True:
            need(b.clock()<end,'original owned service graceful deadline')
            if complete():return
            b.sleep(min(.02,max(0,end-b.clock())))
    if done.is_file():
        wait_complete(min(deadline,b.clock()+20));return dict(requested=False,already_clean=ref(done))
    remaining=min(5,deadline-b.clock());need(remaining>0,'original live deadline before service TERM')
    result=run([sys.executable,'-B','-c',code,str(entry.parent),str(entry),str(trial)],capture_output=True,timeout=remaining)
    need(result.returncode==0,'original owned service terminate failed')
    end=min(deadline,b.clock()+20) # Original prepared launcher owner.wait(timeout=20).
    wait_complete(end)
    return dict(requested=True,manager=ref(done))


def live(route_ref,tail,backend=None):
    b=backend or Backend();r=load(route_ref);need(r['schema']=='post-g1-link-route-v1','route schema');verify_gate(r['gate']);pins(r['files']);c=profile(r['configuration'],r['proxy']);trial=Path(r['trial']);output=Path(r['proxy_output']);need(not output.exists(),'fresh proxy output')
    need(tail.count('--trial')==1 and tail[tail.index('--trial')+1]==str(trial),'exact original trial')
    if backend is None:
        own=process_info(os.getpid());publish_group_receipt(trial/'link-live-owner-v1.json',dict(schema='post-g1-live-group-v1',route=route_ref,recorded_ns=time.monotonic_ns(),**own))
    proxy=child=None;error=None;closed=None;old_handlers={}
    def interrupted(signum,frame):raise InterruptedError('owned live-stage signal '+str(signum))
    try:
        if backend is None:
            for sig in (signal.SIGTERM,signal.SIGINT):old_handlers[sig]=signal.signal(sig,interrupted)
        with (trial/'link-proxy.log').open('xb')as log:
            # Deliberately inherit StageOwner session/process group. No setsid,
            # detached session, daemon service or unrelated process discovery.
            proxy=b.popen([sys.executable,'-B',r['proxy']['path'],'--plan',r['configuration']['path'],'--plan-sha256',r['configuration']['sha256'],'--output',str(output)],stdout=log,stderr=subprocess.STDOUT)
            deadline=b.clock()+2
            while not(output/'ready.json').is_file():
                need(proxy.poll()is None,'proxy exited before ready');need(b.clock()<deadline,'proxy startup deadline');b.sleep(.01)
            ready(json.loads((output/'ready.json').read_text()),c);need(proxy.poll()is None,'proxy died at readiness')
            child=b.popen([sys.executable,'-B',r['original_live']['path'],*tail])
            deadline=b.clock()+120
            while child.poll()is None:
                need(proxy.poll()is None,'proxy died during live stage');need(b.clock()<deadline,'original live deadline');b.sleep(.02)
            need(child.poll()==0 and b.clock()<deadline,'original live failed or deadline')
    except BaseException as exc:error=type(exc).__name__+':'+str(exc)
    finally:
        try:
            if child is not None and child.poll()is None:
                try:
                    if error is not None and backend is None:graceful_service(r,tail,deadline,b)
                finally:stop(child)
        except BaseException as exc:error=(error or '')+';owned child teardown:'+repr(exc)
        if proxy is not None:
            try:closed=stop(proxy)
            except BaseException as exc:error=(error or '')+';proxy teardown:'+repr(exc)
        for sig,handler in old_handlers.items():signal.signal(sig,handler)
    try:
        need(closed is not None and closed==dict(exit=0,forced=False),'proxy clean process exit')
        accounting=audit_proxy(output,c)
        pins(r['files'])
    except BaseException as exc:error=(error or '')+';terminal:'+repr(exc)
    write(trial/'link-live-result-v1.json',dict(schema='post-g1-link-live-result-v1',route=route_ref,success=error is None,error=error,proxy_process=closed,proxy_result=ref(output/'RESULT.json')if(output/'RESULT.json').is_file()else None,accounting=locals().get('accounting'),admission=False))
    return error is None

def publish_group_receipt(path,value):
    # Publish a complete create-once receipt; existence must imply closed JSON.
    with tempfile.TemporaryDirectory(prefix='.link-owner-',dir=Path(path).parent) as folder:
        complete=Path(folder)/'receipt.json'
        write(complete,value)
        os.link(complete,path)


def process_info(pid):
    try:fields=(Path('/proc')/str(pid)/'stat').read_text().rsplit(')',1)[1].split()
    except FileNotFoundError:return None
    return dict(pid=pid,parent_pid=int(fields[1]),pgid=int(fields[2]),session=int(fields[3]),start_ticks=int(fields[19]))


def group_receipt(value,parent,route_ref,started_ns,now_ns,info=process_info):
    need(value['schema']=='post-g1-live-group-v1'and value['route']==route_ref,'exact live route group receipt')
    need(all(type(value[k])is int for k in ('pid','parent_pid','pgid','session','start_ticks','recorded_ns')),'exact group integers')
    need(value['parent_pid']==parent and value['pid']==value['pgid']==value['session'] and value['pid']>1,'owned direct StageOwner group')
    need(started_ns<=value['recorded_ns']<=now_ns and now_ns-value['recorded_ns']<=1_000_000_000,'fresh live group receipt')
    current=info(value['pid']);need(current is not None and all(current[k]==value[k]for k in current),'live group PID identity')
    return {k:value[k]for k in ('pid','parent_pid','pgid','session','start_ticks')}


class Supervisor(Backend):
    nano=staticmethod(time.monotonic_ns);info=staticmethod(process_info);killpg=staticmethod(os.killpg)
    @staticmethod
    def children(parent):
        try:return [int(x)for x in(Path('/proc')/str(parent)/'task'/str(parent)/'children').read_text().split()]
        except FileNotFoundError:return []


def original_cleanup(plan,output,run=subprocess.run):
    step=plan['cleanup'];pins(plan['files']);need(step['entrypoint']in step['argv']and plan['files'].get(step['entrypoint'])==sha(step['entrypoint']),'exact original cleanup entry')
    need(Path(step['entrypoint']).name=='short_launch.py'and step['argv'][:3]==[step['executable']['invoke_path'],'-B',step['entrypoint']]and step['argv'][-1]=='--cleanup','original P8 cleanup argv')
    need(str(Path(step['argv'][0]).resolve())==step['executable']['real_file']['path']and sha(step['argv'][0])==step['executable']['real_file']['sha256'],'original cleanup interpreter')
    with Path(output).open('xb')as log:outcome=run(step['argv'],cwd=step['cwd'],env=step['environment'],timeout=10,stdout=log,stderr=subprocess.STDOUT)
    need(outcome.returncode==0,'original cleanup command failed')
    trial=Path(step['argv'][step['argv'].index('--trial')+1]);service=trial/'lifetime/service-command.json'
    if not service.exists():return dict(clean=True,scope='No managed service receipt; original cleanup started no service.')
    command=json.loads(service.read_text());manager=json.loads((trial/'lifetime/manager-cleanup.json').read_text())
    need(command['unit']=='teleop-v2-owner-'+command['scope_id']+'.service'and manager['scope_id']==command['scope_id']and manager['shared_cleanup_complete']is True and manager['errors']==[]and manager['exit_status']=='0','original managed teardown proof')
    return dict(clean=True,manager=ref(trial/'lifetime/manager-cleanup.json'))


def run_component(argv,plan,case,route_ref,output,backend=None,cleanup=original_cleanup):
    """Bounded owned runner; capture only direct groups while its Popen lives."""
    b=backend or Supervisor();started=b.clock();started_ns=b.nano();process=None;groups={};receipt_seen=False;error=None;clean=None;signals=[];code=None
    output=Path(output);output.mkdir(exist_ok=False)
    def capture():
        nonlocal receipt_seen
        if process.poll()is not None:return
        path=Path(case['trial'])/'link-live-owner-v1.json'
        if not receipt_seen and path.exists():
            receipt_seen=True;value=json.loads(path.read_text());owned=group_receipt(value,process.pid,route_ref,started_ns,b.nano(),b.info);groups[owned['pid']]=owned
        for pid in b.children(process.pid):
            row=b.info(pid)
            if row is not None and row['parent_pid']==process.pid and row['pid']==row['pgid']==row['session']:
                previous=groups.get(pid);need(previous is None or previous==row,'changed owned stage group identity');groups[pid]=row
    def fence(row):
        current=b.info(row['pid'])
        if current is not None:need(all(current[k]==row[k]for k in ('pid','pgid','session','start_ticks')),'no signal after group PID reuse')
        # A captured group remains owned after its leader exits. If the numeric
        # PID has been reused, the check above rejects every signal.
        for sig in (signal.SIGTERM,signal.SIGKILL):
            current=b.info(row['pid'])
            if current is not None:need(all(current[k]==row[k]for k in ('pid','pgid','session','start_ticks')),'no signal after group PID reuse')
            try:b.killpg(row['pgid'],sig);signals.append(dict(group=row['pgid'],signal=int(sig)))
            except ProcessLookupError:break
            if sig==signal.SIGTERM:b.sleep(.2)
    try:
        with(output/'original-runner.log').open('xb')as log:
            process=b.popen(argv,cwd=plan['analysis']['cwd'],env=plan['analysis']['environment'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            while True:
                capture();code=process.poll()
                need(b.clock()-started<195,'outer195s deadline')
                if code is not None:break
                b.sleep(.05)
            need(code==0,'original P8 runner failed')
    except BaseException as exc:
        error=type(exc).__name__+':'+str(exc)
    finally:
        if error is not None and process is not None:
            for row in groups.values():
                try:fence(row)
                except BaseException as exc:error+=';owned group:'+repr(exc)
            try:
                # Original runner has its own new session; captured Popen handle
                # establishes that group independently of untrusted receipts.
                if process.poll()is None:
                    b.killpg(process.pid,signal.SIGTERM)
                    try:process.wait(timeout=1)
                    except subprocess.TimeoutExpired:b.killpg(process.pid,signal.SIGKILL);process.wait(timeout=1)
            except BaseException as exc:error+=';runner teardown:'+repr(exc)
            try:clean=cleanup(plan,output/'original-cleanup.log')
            except BaseException as exc:error+=';original cleanup:'+repr(exc)
        result=dict(schema='post-g1-component-supervision-v1',success=error is None,error=error,returncode=code,groups=list(groups.values()),signals=signals,original_cleanup=clean,outer_hard_s=195,admission=False)
        write(output/'RESULT.json',result)
    return type('Outcome',(),{'returncode':0 if error is None else 1})()


def sequence(spec_ref,output,consumer=None,run=None):
    spec=load(spec_ref);need(spec['schema']=='post-g1-link-sequence-v1'and [x['added_rtt_ms']for x in spec['cases']]==[0,40,80,120],'ordered exact delay sequence');pins(spec['files']);output=Path(output);output.mkdir(exist_ok=False);results=[];error=None;current=None
    try:
        gate=consume(spec['g1'],output/'G1_CONSUMED.json',consumer)
        for case in spec['cases']:
            current=case
            need(case['profile']in spec['profiles'],'selected route profile');need(load(case['profile'])['added_rtt_ms']==case['added_rtt_ms'],'case profile delay')
            prepared=prepare(case['trial'],spec['tools'],case['profile'],gate);p=load(prepared['plan']);pins(p['files'])
            runner=Path(p['analysis']['entrypoint']).with_name('run_short_g1.py');need(p['files'].get(str(runner))==sha(runner),'original P8 executor pin')
            argv=[p['live_simulation']['argv'][0],'-B',str(runner),'--plan',prepared['plan']['path'],'--plan-sha256',prepared['plan']['sha256'],'--output',case['execution_output']]
            outcome=run(argv,cwd=p['analysis']['cwd'],env=p['analysis']['environment'],timeout=195)if run else run_component(argv,p,case,prepared['route'],output/('supervision-%03dms'%case['added_rtt_ms']))
            if run is None:need(outcome.returncode==0,'original route runner/supervision failed')
            executed=Path(case['execution_output'])/'RESULT.json';value=json.loads(executed.read_text());live_result=json.loads((Path(case['trial'])/'link-live-result-v1.json').read_text())
            results.append(dict(added_rtt_ms=case['added_rtt_ms'],plan=prepared['plan'],execution=ref(executed),route=prepared['route'],success=outcome.returncode==0 and value['success']is True and live_result['success']is True))
            need(results[-1]['success'],'original route case failed')
            before=json.loads((Path(case['trial'])/'runtime/source-before.json').read_text());after=json.loads((Path(case['trial'])/'runtime/source-after.json').read_text());need({k:v for k,v in before.items()if k!='at_utc'}=={k:v for k,v in after.items()if k!='at_utc'}and before['source_sha256']==spec['g1']['identity']['source'],'original runtime source unchanged')
            pins(p['files'])
    except BaseException as exc:error=type(exc).__name__+':'+str(exc)
    finally:write(output/'RESULT.json',dict(schema='post-g1-link-sequence-result-v1',spec=spec_ref,cases=results,failed_case=current if error else None,complete=error is None and len(results)==4,error=error,admission=False,scope='Application-stream delay only; original component verdicts retained. No remote/WAN/optical qualification.'))
    return error is None

def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='mode',required=True)
    s=sub.add_parser('sequence');s.add_argument('--plan',required=True);s.add_argument('--plan-sha256',required=True);s.add_argument('--output',required=True)
    l=sub.add_parser('live');l.add_argument('--route',required=True);l.add_argument('--route-sha256',required=True);l.add_argument('tail',nargs=argparse.REMAINDER)
    a=p.parse_args()
    if a.mode=='sequence':return not sequence(dict(path=a.plan,sha256=a.plan_sha256),a.output)
    return not live(dict(path=a.route,sha256=a.route_sha256),a.tail[1:]if a.tail[:1]==['--']else a.tail)
if __name__=='__main__':raise SystemExit(main())
