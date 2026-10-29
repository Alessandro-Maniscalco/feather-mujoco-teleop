"""Finite current browser/RGB course over reviewed local modeled SOCKS delay."""
from pathlib import Path
import argparse, gzip, hashlib, importlib.util, json, os, re, signal, subprocess, sys, time
import route_endurance as pins

ROUTE_RETAINED_CAP_BYTES=pins.moving_storage_bytes(pins.moving_retention())+257*1024**2
COLD_RETAINED_CAP_BYTES=(64+64+16)*1024**2

REVIEWED=Path(__file__).resolve().parent/'route_helpers'

def write(path,value):
    with Path(path).open('x') as f:json.dump(value,f,indent=2,allow_nan=False);f.write('\n')

def module(path,name):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m

def environment():return dict(os.environ,PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',MUJOCO_GL='egl')

def source_binding(minimal,candidate,extra=()):
    # The owner additionally emits its complete selected source/build/dependency manifest.
    paths=set()
    for folder in (Path(minimal),Path(minimal).parent/'operator-app'):
        paths.update(p for p in folder.iterdir() if p.is_file() and p.suffix in ('.py','.mjs','.js','.json'))
    for folder in (Path(candidate)/'src',Path(candidate)/'tools',Path(candidate)/'profiles',Path(candidate)/'operator',Path(candidate)/'qualification/build',Path(candidate)/'build'):
        paths.update(p for p in folder.rglob('*') if p.is_file() and not {'__pycache__','node_modules'}.intersection(p.parts) and p.suffix in ('.py','.mjs','.js','.json','.xml','.so','.yaml'))
    paths.update(p for name in ('REQUIREMENTS_and_SPECS.md','REQUIREMENTS.md') if (p:=Path(minimal).parent/name).is_file())
    paths.update(Path(p).resolve() for p in extra)
    return {str(p.absolute()):pins.digest(p) for p in sorted(paths)}

def runtime_identity():
    import importlib.metadata,platform
    return dict(python=sys.version,executable=pins.reference(Path(sys.executable).resolve()),platform=platform.platform(),dependencies={d.metadata['Name']:d.version for d in importlib.metadata.distributions() if d.metadata['Name']})

def unchanged(binding):
    for p,h in binding.items():pins.need(Path(p).is_file() and pins.digest(p)==h,'source/build/config drift: '+p)

def relocate_browser_helper(original,output,candidate=None):
    """Pin the canonical decoder and rewrite only its relative import."""
    marker="import {createParkReadiness} from './park_readiness.mjs';"
    pins.need(Path(original).read_text().count(marker)==1,'exact browser helper import')
    source=Path(original).absolute().with_name('park_readiness.mjs')
    target=Path(output).absolute().with_name('park_readiness.mjs')
    root=Path(candidate).absolute() if candidate is not None else Path(original).absolute().parent.parent/'neck-follow/candidate'
    decoder=root/'operator/camera/control-wire.mjs'
    source_ref=pins.reference(source);decoder_ref=pins.reference(decoder)
    pins.need(source!=target,'separate browser helper output required')
    anchor=b"'../neck-follow/candidate/operator/camera/control-wire.mjs'"
    data=source.read_bytes();pins.need(data.count(anchor)==1,'exact canonical decoder import')
    output_data=data.replace(anchor,("'"+decoder.as_uri()+"'").encode(),1)
    with target.open('xb') as dst:dst.write(output_data)
    return dict(original=source_ref,generated=pins.reference(target),control_wire=decoder_ref)

def verify_browser_binding(adapter,source):
    original=pins.verify(adapter['original']);generated=pins.verify(adapter['generated'])
    marker="import {createParkReadiness} from './park_readiness.mjs';"
    requires=generated.read_text().count(marker)
    pins.need(requires in (0,1) and original.read_text().count(marker)==requires,'exact browser helper import')
    if requires:pins.need(source.get(str(original))==adapter['original']['sha256'],'browser source manifest binding')
    if not requires:
        pins.need('park_readiness' not in adapter,'unexpected browser helper binding')
        return
    helper=adapter.get('park_readiness');pins.need(type(helper)is dict and set(helper)=={'original','generated','control_wire'},'browser helper binding required')
    expected=original.with_name('park_readiness.mjs');copy=generated.with_name('park_readiness.mjs')
    pins.need(helper['original']['path']==str(expected) and helper['generated']['path']==str(copy),'browser helper path binding')
    pins.need(source.get(str(expected))==helper['original']['sha256'],'browser helper source manifest binding')
    decoder=pins.verify(helper['control_wire'])
    pins.need(source.get(str(decoder))==helper['control_wire']['sha256'],'control-wire source manifest binding')
    source_helper=pins.verify(helper['original']);copy_helper=pins.verify(helper['generated'])
    anchor=b"'../neck-follow/candidate/operator/camera/control-wire.mjs'"
    data=source_helper.read_bytes();pins.need(data.count(anchor)==1,'exact canonical decoder import')
    pins.need(copy_helper.read_bytes()==data.replace(anchor,("'"+decoder.as_uri()+"'").encode(),1),'browser helper derived bytes mismatch')

def adapt_browser(original,output,port,candidate=None):
    pins.need(type(port)is int and 1<=port<=65535 and port!=17890,'bounded SOCKS port')
    raw=Path(original).read_text();anchor='const browser=await chromium.launch({'
    pins.need(raw.count(anchor)==1,'exact browser launch anchor')
    # The selected 32 s route uses a bounded 128 MiB raw browser history.
    cap=128*1024**2;profile=pins.moving_retention()
    pins.need(cap<=profile['browser_uncompressed_limit_bytes'] and cap+1024**2<=profile['browser_retained_allowance_bytes'],'browser cap within retained profile')
    old_cap='written>64*1024**2';pins.need(raw.count(old_cap)==1,'exact browser cap anchor')
    raw=raw.replace(old_cap,'written>128*1024**2',1)
    # The URL and original controller/course/readback semantics stay byte-for-byte.
    adapted=raw.replace(anchor,anchor+"proxy:{server:'socks5://127.0.0.1:"+str(port)+"',bypass:'<-loopback>'},",1)
    # Chromium has an implicit loopback bypass; this explicit subtraction is essential.
    args="args:['--use-gl=angle'";pins.need(adapted.count(args)==1,'exact Chromium args anchor')
    adapted=adapted.replace(args,"args:['--proxy-bypass-list=<-loopback>','--use-gl=angle'",1)
    with Path(output).open('x') as f:f.write(adapted)
    helper=relocate_browser_helper(original,output,candidate)
    return dict(original=pins.reference(original),generated=pins.reference(output),park_readiness=helper,proxy='socks5://127.0.0.1:'+str(port),loopback_bypass_disabled=True,browser_uncompressed_limit_bytes=cap)

def compress_proxy(proxy_path,auditor_path,out):
    """Byte-bound storage-only variants; all logical wire bytes remain original."""
    proxy=Path(proxy_path).read_text();audit=Path(auditor_path).read_text()
    before='with (self.out/"events.jsonl").open("xb") as log,(self.out/"wire.bin").open("xb") as wire:'
    after='with (self.out/"events.jsonl").open("xb") as log,gzip.open(self.out/"wire.bin.gz","xb",compresslevel=1) as wire:'
    pins.need(proxy.count(before)==1,'exact reviewed wire writer anchor')
    proxy='import gzip,shutil\n'+proxy.replace(before,after).replace('("events.jsonl","wire.bin")','("events.jsonl","wire.bin.gz")')
    old='report[name+"_sha256"]=sha(p.read_bytes())'
    pins.need(proxy.count(old)==1,'exact reviewed wire digest anchor')
    proxy=proxy.replace(old,'report[name+"_sha256"]=sha(gzip.decompress(p.read_bytes()) if name=="wire.bin.gz" else p.read_bytes())')
    old='if payload is not None:wire.write(payload)'
    pins.need(proxy.count(old)==1,'exact reviewed wire write anchor')
    proxy=proxy.replace(old,'if shutil.disk_usage(self.out).free < 8*1024**3+16*1024**2:raise ValueError("8GiB evidence reserve")\n                    '+old)
    old="def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()"
    pins.need(audit.count(old)==1,'exact reviewed auditor digest anchor')
    audit='import gzip\n'+audit.replace(old,"def sha(p):\n    raw=Path(p).read_bytes();return hashlib.sha256(gzip.decompress(raw) if Path(p).name=='wire.bin.gz' else raw).hexdigest()")
    audit=audit.replace("'wire.bin'","'wire.bin.gz'")
    old="wire=(output/'wire.bin.gz').read_bytes()";pins.need(audit.count(old)==1,'exact reviewed auditor wire read anchor')
    audit=audit.replace(old,"wire=gzip.decompress((output/'wire.bin.gz').read_bytes())")
    paths=[]
    for name,text in (('proxy-compressed.py',proxy),('proxy-auditor-compressed.py',audit)):
        path=Path(out)/name
        with path.open('x') as f:f.write(text)
        paths.append(path)
    return paths,dict(original_proxy=pins.reference(proxy_path),original_auditor=pins.reference(auditor_path),generated=[pins.reference(p) for p in paths],scope='Only lossless gzip wire persistence and independent uncompressed hash/read; complete original wire/times/order/failures retained. Reserve failure makes evidence incomplete.')

def wait_file(path,process,seconds):
    end=time.monotonic()+seconds
    while not Path(path).is_file():
        if process.poll()is not None:raise RuntimeError('process_closed_before_ready:'+str(process.returncode))
        if time.monotonic()>=end:raise TimeoutError('readiness deadline')
        time.sleep(.05)
    return json.loads(Path(path).read_text())

def terminate(process):
    if process is None:return None
    forced=False
    if process.poll()is None:
        process.terminate()
        try:process.wait(timeout=5)
        except subprocess.TimeoutExpired:forced=True;process.kill();process.wait(timeout=5)
    return dict(returncode=process.returncode,forced=forced)

def stop_owner(runtime,minimal):
    row=json.loads((Path(runtime)/'service-command.json').read_text());token=row['scope_id']
    pins.need(re.fullmatch('[0-9a-f]{32}',token) and row['unit']=='teleop-v2-owner-'+token+'.service','exact owned service')
    argv=row['command'];entry=str((Path(minimal)/'preview.py').resolve())
    pins.need(entry in argv and '--owner' in argv and '--output' in argv and str(Path(runtime).resolve()) in argv,'attributed current preview service')
    return subprocess.run(['systemctl','--user','kill','--kill-whom=main','--signal=SIGINT',row['unit']],timeout=10,check=False).returncode

def cleanup_originals(runtime):
    runtime=Path(runtime);launch=json.loads((runtime/'launch-result.json').read_text());manager=json.loads((runtime/'manager-cleanup.json').read_text());result=json.loads((runtime/'preview-result.json').read_text())
    pins.need(launch['invoker_exit_code']==0 and launch['private_directory_absent'] is True and manager['shared_cleanup_complete'] is True and manager['errors']==[] and manager['exit_status']=='0','owned cleanup proof')
    pins.need(result['cleanup_errors']==[] and result['evidence_incomplete'] is False and result['minimal_records']['complete'] is True,'complete originals/cleanup')
    rec=result['recorder'];pins.need(rec['dropped']==0 and rec['drained'] is True and rec['offered']==rec['published']==rec['consumed']==rec['written'],'original producer accounting')
    for worker in result['workers'].values():pins.need(worker['exit_code']==0 and worker['forced'] is False,'worker cleanup')
    return dict(launch=pins.reference(runtime/'launch-result.json'),manager=pins.reference(runtime/'manager-cleanup.json'),original_records=rec['written'])

def write_owner_launch_witness(out,started_ns,boot_id,minimal):
    """Persist original pre-Popen owner-launch time; interrupted writes never pass."""
    out=Path(out).absolute();source=out/'source-before.json'
    pins.need(type(started_ns)is int and isinstance(boot_id,str) and bool(boot_id),'original_runner_start_identity')
    witness=dict(schema='minimal-owner-launch-witness-v1',clock_domain='host-monotonic',host_boot_id=boot_id,
        runner_started_ns=started_ns,source_before_sha256=pins.digest(source),launcher_sha256=pins.digest(__file__),
        preview_path=str((Path(minimal)/'preview.py').resolve()))
    with (out/'owner-launch.json').open('x') as f:
        witness['started_ns']=time.monotonic_ns();json.dump(witness,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
    return witness

def owner_arguments(a):
    cpu=getattr(a,'owner_cpu',None)
    if cpu is None:return []
    pins.need(type(cpu)is int and cpu in os.sched_getaffinity(0),'available owned CPU required')
    return ['--owner-cpu',str(cpu)]

def route_run(a):
    out=Path(a.output).absolute();out.mkdir(parents=True,exist_ok=False)
    minimal=Path(a.minimal).absolute();candidate=Path(a.candidate).absolute();env=environment();started=time.monotonic_ns()
    result=dict(schema='minimal-current-route-execution-v1',admission=False,g3='Incomplete',route_kind='local-modeled-application-stream',configured_added_rtt_ms=a.rtt,started_ns=started,clock_domain='host-monotonic',host_boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),scope='All browser HTTP/control/WebSocket/media bytes use local SOCKS; native internal LiveKit stays local. No WAN, geographic, packet or optical claim.')
    owner=browser=proxy=None;logs=[];binding=None
    try:
        proxy_module=module(a.proxy,'reviewed_route_proxy');config=proxy_module.validate(proxy_module.profile(a.rtt))
        generated,compression=compress_proxy(a.proxy,a.proxy_auditor,out);write(out/'proxy-compression-binding.json',compression);auditor=module(generated[1],'reviewed_route_auditor_compressed')
        # Estimate, never quota adequacy: root selects retained budget; every original remains.
        result['storage']=pins.storage_preflight(out,max(a.retained_bytes,ROUTE_RETAINED_CAP_BYTES))
        result['storage']['bound_components_mib']=dict(owner_originals=256,owner_journals=128,browser_declared_allowance=257,proxy_combined_wire_events_including_gzip_overhead=257,metadata=16)
        result['storage']['estimate_only']=False
        retention=out/'retention.json';write(retention,pins.moving_retention());retention_sha=pins.digest(retention)
        pins.load_moving_retention(retention,retention_sha,session_seconds=240);result['retention']=pins.reference(retention)
        binding=source_binding(minimal,candidate,(a.python,a.node,a.proxy,a.proxy_auditor,__file__,retention));write(out/'source-before.json',binding);identity=runtime_identity();write(out/'runtime-identity-before.json',identity)
        course=out/'course.json'
        with (out/'course.log').open('x') as log:subprocess.run([a.python,'-B',str(minimal/'qualification_course.py'),'--candidate',str(candidate),'--output',str(course)],env=env,stdout=log,stderr=subprocess.STDOUT,timeout=15,check=True)
        write(out/'proxy-profile.json',config);adapter=adapt_browser(minimal/'qualification_browser.mjs',out/'browser-adapter.mjs',config['listen_port'],candidate);verify_browser_binding(adapter,binding);write(out/'browser-binding.json',adapter)
        def launch(argv,name):
            f=(out/(name+'.log')).open('x');logs.append(f);return subprocess.Popen(argv,env=env,stdout=f,stderr=subprocess.STDOUT)
        proxy=launch([a.python,'-B',str(generated[0]),'--plan',str(out/'proxy-profile.json'),'--plan-sha256',pins.digest(out/'proxy-profile.json'),'--output',str(out/'proxy')],'proxy')
        auditor.ready(wait_file(out/'proxy/ready.json',proxy,5),config)
        write_owner_launch_witness(out,started,result['host_boot_id'],minimal)
        owner=launch([a.python,'-B',str(minimal/'preview.py'),'--candidate',str(candidate),'--attended','--record-qualification','--course',str(course),'--seconds','240','--qualification-retention',str(retention),'--qualification-retention-sha256',retention_sha,'--output',str(out/'runtime'),*owner_arguments(a)],'owner')
        ready=wait_file(out/'runtime/ready.json',owner,20);result['readiness_ns']=ready['original_ns']-started;pins.need(0<=result['readiness_ns']<=20_000_000_000,'20s startup')
        from cold_endurance import passive_session
        bootstrap=passive_session(out/'bootstrap-original.json');result['session_id']=bootstrap['stamp']['session_epoch'];result['source_clock_epoch']=bootstrap['clock_epoch']
        start=json.loads((out/'runtime/owner-start.json').read_text());pid=start['owner_pid'];stat=(Path('/proc')/str(pid)/'stat').read_text();result['process']=dict(pid=pid,start_ticks=int(stat.rsplit(')',1)[1].split()[19]));result['scope_id']=start['scope_id']
        browser=launch([a.node,str(out/'browser-adapter.mjs'),str(out/'browser'),str(course)],'browser');result['browser_returncode']=browser.wait(timeout=85)
    except BaseException as error:result['error']=type(error).__name__+':'+str(error)
    finally:
        try:result['browser_cleanup']=terminate(browser)
        except Exception as error:result['browser_cleanup_error']=repr(error)
        if owner is not None:
            try:
                if owner.poll()is None:result['stop_returncode']=stop_owner(out/'runtime',minimal)
                result['owner_returncode']=owner.wait(timeout=20)
            except BaseException as error:result['owner_cleanup_error']=repr(error)
        try:result['proxy_cleanup']=terminate(proxy)
        except Exception as error:result['proxy_cleanup_error']=repr(error)
        for f in logs:f.close()
        try:
            result['owned_cleanup']=cleanup_originals(out/'runtime')
        except BaseException as error:result['owned_cleanup_error']=type(error).__name__+':'+str(error)
        try:
            if binding is not None:
                unchanged(binding);pins.need(runtime_identity()==identity,'dependency/interpreter drift');result['source_unchanged']=True
                for ref in compression['generated']:pins.verify(ref)
                verify_browser_binding(adapter,binding)
            pins.need('owned_cleanup' in result,'independent owned cleanup readback failed')
            pins.need(not result.get('browser_cleanup_error') and not result.get('proxy_cleanup_error'),'independent process cleanup failed')
            with gzip.open(out/'browser/browser-originals.jsonl.gz','rt')as stream:first=json.loads(next(stream))
            ready_mark=next(m for m in first['markers']if m['name']=='ready');pins.need(ready_mark['session_epoch']==result['session_id'],'bootstrap/original browser session');result['native_capture_epoch']=json.loads((out/'runtime/preview-result.json').read_text())['route']['capture_epoch']
            result['proxy_readback']=auditor.audit_proxy(out/'proxy',config)
            pins.need(result.get('browser_returncode')==0 and result.get('owner_returncode')==0 and not result.get('error') and not result.get('owner_cleanup_error'),'execution failure')
            with (out/'normal-reader.log').open('x') as log:
                code=subprocess.run([a.python,'-B',str(minimal/'read_g34_course.py'),str(out/'runtime'),'--candidate',str(candidate),'--course',str(out/'course.json'),'--browser',str(out/'browser'),'--output',str(out/'normal-readback.json'),*(['--rhoda'] if getattr(a,'rhoda',False) else [])],env=env,stdout=log,stderr=subprocess.STDOUT,timeout=60,check=False).returncode
            result['normal_reader_returncode']=code
            pins.need(code==0,'independent current normal reader failed')
            result['g3']='Pass scoped local modeled route components; root reviews remaining timing/fault obligations';result['scoped_pass']=True
        except BaseException as error:result['readback_error']=type(error).__name__+':'+str(error);result['scoped_pass']=False
        result['finished_ns']=time.monotonic_ns();result['wall_s']=(result['finished_ns']-started)/1e9
        write(out/'runner-result.json',result)
    return result

def audit_courses(outputs,*,rtts=None,count=None):
    """Reuse source-bound original reader reports; never rerun a completed course."""
    pins.need(count is None or len(outputs)==count,'exact declared fresh course count');seen=set();epochs=set();sessions=set();scopes=set();previous=None;identity=None;evidence=[];observed=[];boot=None
    for output in outputs:
        out=Path(output);receipt=json.loads((out/'runner-result.json').read_text());pins.need(receipt.get('scoped_pass') is True and receipt.get('source_unchanged') is True,'passing source-bound route execution')
        pins.need(receipt['started_ns']<receipt['finished_ns'] and(previous is None or receipt['started_ns']>=previous),'serialized original execution brackets');previous=receipt['finished_ns']
        if boot is None:boot=receipt['host_boot_id']
        pins.need(receipt['host_boot_id']==boot and receipt['clock_domain']=='host-monotonic','same original runner boot clock')
        fresh=(boot,receipt['process']['pid'],receipt['process']['start_ticks']);pins.need(fresh not in seen and receipt['scope_id']not in scopes and receipt['session_id']not in sessions and receipt['source_clock_epoch']not in epochs,'fresh actual process/session/clock/scope');seen.add(fresh);scopes.add(receipt['scope_id']);sessions.add(receipt['session_id']);epochs.add(receipt['source_clock_epoch'])
        source=json.loads((out/'source-before.json').read_text());unchanged(source)
        browser_binding=out/'browser-binding.json'
        if browser_binding.is_file():verify_browser_binding(json.loads(browser_binding.read_text()),source)
        else:pins.need(not any(Path(p).name=='park_readiness.mjs' for p in source),'browser helper binding required')
        environment=json.loads((out/'runtime-identity-before.json').read_text());current=(source,environment)
        if identity is None:identity=current
        pins.need(current==identity,'same exact source/build/dependency identity across courses')
        report=json.loads((out/'normal-readback.json').read_text());pins.need(report['passed'] is True,'independent complete original course reader')
        for path,sha in report['bound_input_files'].items():pins.verify(dict(path=path,sha256=sha))
        pins.verify(report['composition_reader']);pins.verify(report['shared_decoder']);cleanup_originals(out/'runtime')
        compression=json.loads((out/'proxy-compression-binding.json').read_text());auditor=module(pins.verify(compression['generated'][1]),'fresh_route_original_auditor');config=json.loads((out/'proxy-profile.json').read_text());auditor.audit_proxy(out/'proxy',config)
        observed.append(receipt['configured_added_rtt_ms']);evidence.append(dict(execution=pins.reference(out/'runner-result.json'),reader=pins.reference(out/'normal-readback.json')))
    if rtts is not None:pins.need(observed==rtts,'exact ordered0/40/80/120ms modeled routes')
    return dict(schema='minimal-g34-course-composition-v1',scoped_pass=True,count=len(outputs),configured_rtts_ms=observed,evidence=evidence,admission=False,g3='Declared local modeled application-stream components only; no WAN/Quest/optical claim',g4='Incomplete: historical2h/100freshgrabs perarm/50recoveries remain; three fresh courses are repetition evidence only')

def parser():
    p=argparse.ArgumentParser(description=__doc__);s=p.add_subparsers(dest='mode',required=True);r=s.add_parser('run')
    for key in ('python','candidate','minimal','node','output'):r.add_argument('--'+key,required=True)
    r.add_argument('--rhoda',action='store_true',help='Explicit current Rhoda motion/timing reader; preserved default keeps historical assertions');r.add_argument('--owner-cpu',type=int);r.add_argument('--retained-bytes',type=int,default=96*1024**2,help='Declared retained compressed evidence estimate; not a quota or adequacy claim');r.add_argument('--rtt',type=int,choices=(0,40,80,120),required=True);r.add_argument('--proxy',default=str(REVIEWED/'bounded_link_proxy_v1.py'));r.add_argument('--proxy-auditor',default=str(REVIEWED/'latency_runner_v1.py'))
    a=s.add_parser('audit-routes');a.add_argument('--runs',nargs=4,required=True);a.add_argument('--output',required=True)
    a=s.add_parser('audit-repetitions');a.add_argument('--runs',nargs=3,required=True);a.add_argument('--output',required=True)
    return p

def main():
    a=parser().parse_args()
    if a.mode=='run':result=route_run(a)
    else:
        result=audit_courses(a.runs,rtts=[0,40,80,120]if a.mode=='audit-routes'else None,count=3 if a.mode=='audit-repetitions'else 4);write(a.output,result)
    print(json.dumps(result));return int(not result['scoped_pass'])
if __name__=='__main__':raise SystemExit(main())
