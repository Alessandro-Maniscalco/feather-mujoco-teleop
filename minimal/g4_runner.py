"""Prepare and execute the finite source-bound G4 endurance campaign."""
from pathlib import Path
import argparse, gzip, hashlib, json, math, os, signal, subprocess, sys, time
import route_qualification as route
import route_endurance as pins
import g4_campaign as g4
from moving_endurance import resource_snapshot

TASK_ID='g4_full_campaign_luna_20261025_1410'
NODE_INVOKED=Path('/home/alessandro/.local/bin/node')
THREE_VENDOR=Path('/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2/operator/preview/node_modules/three/build')
PLAYWRIGHT_DEFAULT=Path('/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2/operator/preview/node_modules/playwright/index.mjs')
CHROMIUM_DEFAULT=Path('/home/alessandro/.cache/ms-playwright/chromium-1243/chrome-linux64/chrome')
OWNER_WAIT_GRACE_S=g4.OWNER_WAIT_GRACE_S
BROWSER_ASSET_ROUTES=frozenset(('/', '/app.mjs', '/rgb-view.mjs', '/rgb-packet.mjs', '/stereo-display.mjs',
    '/worker-rgb-decoder.mjs', '/rgb-decode-worker.mjs', '/avc-packet.mjs', '/image-detail-capture.mjs',
    '/control-wire.mjs', '/controller-mapping.mjs', '/control-client.mjs', '/control-http.mjs',
    '/control-owner.mjs', '/xr-input.mjs', '/bounded-history.mjs', '/latency-profile.mjs',
    '/vendor/three.module.js', '/vendor/three.core.js', '/client-build.mjs'))

def verify_browser_asset_closure(assets):
    pins.need(type(assets)is dict and set(assets)==BROWSER_ASSET_ROUTES,
        'exact_20_asset_browser_module_closure_required')

def write_new(path,value):
    with Path(path).open('x') as stream:
        json.dump(value,stream,indent=2,allow_nan=False);stream.write('\n')

def node_binding(env=None):
    env=os.environ if env is None else env
    invoked=Path(env.get('TELEOP_G4_NODE') or NODE_INVOKED)
    pins.need(invoked.is_absolute() and invoked.is_file() and os.access(invoked,os.X_OK),
        'reviewed_executable_node_required')
    real=invoked.resolve(strict=True)
    pins.need(real.is_file() and os.access(real,os.X_OK),'resolved_node_executable_required')
    return dict(invoked_path=str(invoked),resolved_file=pins.reference(real))

def vendor_root_binding(env=None):
    env=os.environ if env is None else env
    root=Path(env.get('TELEOP_G4_THREE_VENDOR') or THREE_VENDOR)
    pins.need(root.is_absolute(),'absolute_three_vendor_directory_required')
    root=root.resolve(strict=True)
    pins.need(all((root/name).is_file() for name in ('three.module.js','three.core.js')),
        'canonical_three_vendor_files_required')
    return root

def browser_file_binding(env,name,default,*,executable=False):
    configured=env.get(name) or str(default)
    resolved=Path(configured).expanduser().resolve(strict=True)
    pins.need(resolved.is_file() and (not executable or os.access(resolved,os.X_OK)),
        'effective_browser_dependency_file_required:'+name)
    return dict(environment_variable=name,configured_value=configured,resolved_path=str(resolved),
        sha256=pins.digest(resolved))

def browser_dependency_binding(env):
    return dict(playwright_module=browser_file_binding(env,'TELEOP_PLAYWRIGHT_MODULE',PLAYWRIGHT_DEFAULT),
        chromium_executable=browser_file_binding(env,'TELEOP_CHROMIUM',CHROMIUM_DEFAULT,executable=True))

def complete_browser_dependency_binding(env,minimal):
    binding=browser_dependency_binding(env)
    minimal=Path(minimal);manifest_path=minimal/'g4_network_observer_dependencies.json'
    manifest=json.loads(manifest_path.read_text())
    pins.need(manifest.get('schema')=='g4-playwright-network-intervention-dependencies-v1' and
        type(manifest.get('files')) is list and 0<len(manifest['files'])<=16,'g4_observer_dependency_manifest')
    entry=Path(binding['playwright_module']['resolved_path']);root=entry.parent.parent
    pins.need(entry==root/'playwright/index.mjs','g4_observer_reviewed_entry_layout')
    files=[];seen=set()
    for row in manifest['files']:
        relative=row.get('relative')
        pins.need(type(relative) is str and not Path(relative).is_absolute() and
            '..' not in Path(relative).parts and relative not in seen and
            relative.split('/')[0] in ('playwright','playwright-core'),'g4_observer_dependency_row')
        seen.add(relative);file=(root/relative).resolve(strict=True)
        pins.need(file.is_relative_to(root) and pins.digest(file)==row.get('sha256'),
            'g4_observer_dependency_hash:'+relative)
        files.append(pins.reference(file))
    pins.need({'playwright/index.mjs','playwright-core/index.mjs','playwright-core/lib/coreBundle.js'}<=seen,'g4_observer_compiled_dependency_required')
    binding['g4_network_observer']=dict(helper=pins.reference(minimal/'g4_network_observer.mjs'),
        manifest=pins.reference(manifest_path),files=files)
    return binding

def browser_child_environment(env,binding):
    return dict(env,TELEOP_PLAYWRIGHT_MODULE=binding['playwright_module']['resolved_path'],
        TELEOP_CHROMIUM=binding['chromium_executable']['resolved_path'])

def served_asset_identity(assets,client_identity):
    identity,module=client_identity(assets)
    pins.need(type(identity.get('client_protocol')) is str and type(identity.get('client_bundle')) is str,
        'served_client_identity_fields_required')
    routes={route:dict(content_type=content_type,sha256=hashlib.sha256(data).hexdigest())
        for route,(data,content_type) in sorted(assets.items())}
    return dict(count=len(assets),routes=routes,client_protocol=identity['client_protocol'],
        client_bundle=identity['client_bundle'],client_build_sha256=hashlib.sha256(module).hexdigest())

def load_served_assets(candidate,vendor_root):
    sys.path[:0]=[str(Path(candidate)/'tools'),str(Path(candidate)/'src')]
    from operator_view import browser_assets,client_identity
    assets=browser_assets(candidate,vendor_root=vendor_root)
    return assets,served_asset_identity(assets,client_identity)

def load_pinned_runtime_identity(path,reference):
    path=Path(path)
    pins.need(pins.reference(path)==reference,'prepared_runtime_identity_reference_changed')
    verified=pins.verify(reference)
    pins.need(verified.absolute()==path.absolute(),'prepared_runtime_identity_path_changed')
    return json.loads(verified.read_text())

def observed_client_bundles(value):
    found=[]
    def visit(item):
        if isinstance(item,dict):
            for key,child in item.items():
                if key in ('client_bundle','clientBundle','X-Teleop-Client-Bundle') and isinstance(child,str):
                    found.append(child)
                visit(child)
        elif isinstance(item,list):
            for child in item:visit(child)
    visit(value)
    return sorted(set(found))

def verify_client_bundle_observation(value,expected):
    observed=observed_client_bundles(value)
    pins.need(bool(observed),'observed_served_client_bundle_required')
    pins.need(observed==[expected],'observed_served_client_bundle_mismatch')
    return dict(expected=expected,observed=observed,observed_available=bool(observed))

def wait_until_exit(process,*,deadline,sample,max_observations,deadline_reason,
        clock=time.monotonic,sleep=time.sleep,cadence=None):
    # Keep one absolute one-second schedule across browser and owner waits.
    # A missed slot is skipped; never fabricate or burst observations to catch up.
    cadence={} if cadence is None else cadence
    now=clock()
    if 'next' not in cadence:cadence['next']=now
    elif cadence['next']<now:
        cadence['next']+=math.floor(now-cadence['next'])+1
    observations=0
    while process.poll() is None:
        now=clock()
        pins.need(now<deadline,deadline_reason)
        if now<cadence['next']:
            sleep(min(cadence['next']-now,deadline-now))
            continue
        slot=cadence['next']
        sample()
        observations+=1
        pins.need(observations<=max_observations,'bounded_original_resource_observations')
        cadence['next']=slot+max(1,math.floor(clock()-slot)+1)
    return observations

def cleanup_owner(owner,runtime,minimal,*,wait_timeout=30,signal_timeout=5):
    if owner is None:return None
    if owner.poll() is not None:return dict(mode='already_exited',returncode=owner.returncode)
    runtime=Path(runtime);service_receipt=runtime/'service-command.json';mode='launcher_sigint_before_service_receipt'
    service_stop_returncode=None;service_stop_error=None;launcher_signal=None;forced=False
    if service_receipt.is_file():
        try:
            service_stop_returncode=route.stop_owner(runtime,minimal)
            mode='exact_owner_service_stop'
        except BaseException as error:
            service_stop_error=repr(error);mode='launcher_sigint_after_service_stop_error'
        if service_stop_returncode not in (None,0):mode='launcher_sigint_after_service_stop_failure'
    if owner.poll() is None and (not service_receipt.is_file() or service_stop_returncode!=0 or service_stop_error):
        owner.send_signal(signal.SIGINT);launcher_signal='SIGINT'
    try:
        returncode=owner.wait(timeout=wait_timeout)
    except subprocess.TimeoutExpired:
        if owner.poll() is None and launcher_signal is None:
            owner.send_signal(signal.SIGINT);launcher_signal='SIGINT'
        try:returncode=owner.wait(timeout=signal_timeout)
        except subprocess.TimeoutExpired:
            forced=True;owner.terminate()
            try:returncode=owner.wait(timeout=signal_timeout)
            except subprocess.TimeoutExpired:
                owner.kill();returncode=owner.wait(timeout=signal_timeout)
        if mode=='exact_owner_service_stop':mode='exact_owner_service_stop_then_launcher_signal'
    return dict(mode=mode,returncode=returncode,service_stop_returncode=service_stop_returncode,
        service_stop_error=service_stop_error,launcher_signal=launcher_signal,forced=forced)

def owner_wait_deadline_ns(ready,seconds=7350,grace_s=OWNER_WAIT_GRACE_S):
    pins.need(type(ready.get('original_ns')) is int and ready['original_ns']>0,
        'original_owner_readiness_time_required')
    return ready['original_ns']+int((seconds+grace_s)*1_000_000_000)

def verify_natural_owner_exit(ready,exited_ns,seconds=7350):
    pins.need(type(exited_ns) is int and exited_ns>=ready['original_ns']+int(seconds*1_000_000_000),
        'owner_exited_before_7350s_natural_deadline')
    return True

def owner_argv(*,python,minimal,candidate,retention_path,retention_sha,output,owner_cpu,course_path):
    return [python,'-B',str(minimal/'preview.py'),'--candidate',str(candidate),
        '--attended','--record-qualification','--course',str(course_path),'--seconds','7350',
        '--owner-cpu',str(owner_cpu),'--qualification-retention',str(retention_path),
        '--qualification-retention-sha256',retention_sha,'--output',str(output/'runtime')]

def browser_argv(*,node,minimal,output,course_path,retention_path,retention_sha,candidate,diagnostic=False):
    command=[node,str(minimal/'g4_browser.mjs'),str(output/'browser'),str(course_path),
        str(retention_path),retention_sha,str(candidate/'operator/camera/control-wire.mjs')]
    return command+['http://127.0.0.1:17890/','90'] if diagnostic else command

def validate_resource_sample(row,limits):
    processes=row.get('processes')
    pins.need(type(row.get('original_ns')) is int and type(processes) is list and
        type(row.get('count')) is int and row['count']==len(processes) and
        type(row.get('threads')) is int and type(row.get('rss_bytes')) is int,
        'original_resource_sample_shape_required')
    pins.need(all(type(p.get(k)) is int for p in processes for k in ('pid','start_ticks','rss_bytes','threads'))
        and all(p['pid']>0 and p['start_ticks']>0 and p['rss_bytes']>=0 and p['threads']>0 for p in processes)
        and row['threads']==sum(p['threads'] for p in processes)
        and row['rss_bytes']==sum(p['rss_bytes'] for p in processes),
        'original_resource_process_sums_required')
    pins.need(0<row['count']<=limits['max_processes'] and
        0<row['threads']<=limits['max_threads'] and
        0<row['rss_bytes']<=limits['max_rss_bytes'],
        'declared_g4_resource_limit_exceeded')
    return True

def runner_python():
    path=Path(sys.executable)
    pins.need(bool(sys.executable) and path.is_absolute() and path.is_file() and os.access(path,os.X_OK),
        'runner_python_executable_required')
    return str(path)

def prepare(*,candidate,minimal,cold_audit,output,owner_cpu,rolling=False,diagnostic=False):
    candidate=Path(candidate).resolve();minimal=Path(minimal).resolve();output=Path(output).resolve()
    pins.need(type(owner_cpu) is int and owner_cpu>=0,'explicit_g4_owner_cpu_required')
    pins.need(not output.exists(),'fresh_g4_preparation_output_required')
    pins.need(diagnostic or cold_audit is not None,'formal_g4_requires_thirty_cold_audit')
    cold=json.loads(Path(cold_audit).read_text()) if not diagnostic else None
    retention_path=minimal/('g4_rolling_retention.json' if rolling else 'g4_diagnostic_retention.json' if diagnostic else 'g4_retention.json');retention_sha=pins.digest(retention_path)
    preflight=(g4.storage_preflight(output.parent,g4.load_retention(retention_path,retention_sha)) if diagnostic else g4.verify_campaign_retention(retention_path,retention_sha,cold,storage_path=output.parent))
    pins.need(candidate.is_dir(),'exact_current_candidate_required')
    pins.need((candidate/'operator/camera/control-wire.mjs').is_file(),'current_control_wire_reader_required')
    environment=route.environment();node=node_binding(environment)
    browser_dependencies=complete_browser_dependency_binding(environment,minimal)
    vendor_root=vendor_root_binding(environment)
    assets,asset_identity=load_served_assets(candidate,vendor_root)
    verify_browser_asset_closure(assets)
    vendor_files=[dict(path=str((vendor_root/name).resolve(strict=True)),
        sha256=pins.digest((vendor_root/name).resolve(strict=True)))
        for name in ('three.module.js','three.core.js')]
    python=runner_python()
    output.mkdir(parents=True,exist_ok=False)
    camera_sources=[candidate/'operator/camera'/name.lstrip('/') for name in assets
        if name not in ('/','/client-build.mjs') and not name.startswith('/vendor/')]
    extra_paths=(*camera_sources,Path(__file__),Path(python),minimal/'g4_browser.mjs',
        minimal/'native_driver/sdk.py',minimal/'native_driver/driver.c',
        minimal/'build/native-driver/BUILD_V1.json',minimal/'build/native-driver/driver.so',
        candidate/'pyproject.toml',candidate/'uv.lock',
        minimal/'read_g4_campaign.py',retention_path,*([] if diagnostic else [Path(cold_audit)]),Path(node['resolved_file']['path']),
        Path(browser_dependencies['playwright_module']['resolved_path']),
        Path(browser_dependencies['chromium_executable']['resolved_path']),
        *(Path(row['path']) for row in browser_dependencies['g4_network_observer']['files']),
        *(Path(row['path']) for row in vendor_files))
    before=route.source_binding(minimal,candidate,extra_paths)
    before[node['invoked_path']]=node['resolved_file']['sha256']
    before[python]=pins.digest(python)
    identity=route.runtime_identity()
    write_new(output/'source-before.json',before);write_new(output/'runtime-identity-before.json',identity)
    course32=output/'qualification-course-32.json'
    with (output/'course-build.log').open('x') as log:
        subprocess.run([python,'-B',str(minimal/'qualification_course.py'),'--candidate',str(candidate),
            '--output',str(course32)],env=environment,stdout=log,stderr=subprocess.STDOUT,
            timeout=30,check=True)
    original=json.loads(course32.read_text())
    from moving_endurance import build_course,validate_course
    motif=build_course(original);validate_course(motif)
    motif_path=output/'moving-source-motif-180.json';write_new(motif_path,motif)
    retention_ref=g4.reference(retention_path)
    course=g4.build_course(motif,motif_ref=g4.reference(motif_path),retention_ref=retention_ref)
    g4.validate_course(course)
    course_path=output/'g4-course.json';write_new(course_path,course)
    preflight_path=output/'storage-preflight.json';write_new(preflight_path,preflight)
    browser_command=browser_argv(node=node['invoked_path'],minimal=minimal,output=output,
        course_path=course_path,retention_path=retention_path,retention_sha=retention_sha,candidate=candidate,diagnostic=diagnostic)
    owner_command=owner_argv(python=python,minimal=minimal,candidate=candidate,
        retention_path=retention_path,retention_sha=retention_sha,output=output,
        owner_cpu=owner_cpu,course_path=course_path)
    result=dict(schema='minimal-g4-preparation-v1',task_id=TASK_ID,admission=False,
        motion_seconds=90 if diagnostic else 7200,browser_source_target_seconds=90 if diagnostic else 7210,owner_session_seconds=7350,
        owner_cpu=owner_cpu,node_executable=node,
        browser_dependencies=browser_dependencies,
        browser_assets=dict(count=len(assets),routes=sorted(assets),vendor_root=str(vendor_root),
            route_identity=asset_identity,three_vendor_files=vendor_files),
        expected=g4.expected_counts(),retention=retention_ref,cold_audit=None if diagnostic else pins.reference(cold_audit),diagnostic_seconds=90 if diagnostic else None,
        source_before=pins.reference(output/'source-before.json'),
        runtime_identity_before=pins.reference(output/'runtime-identity-before.json'),
        course=pins.reference(course_path),motif=pins.reference(motif_path),
        preflight=pins.reference(preflight_path),owner_argv=owner_command,browser_argv=browser_command,
        storage_basis=('Selected512MiB raw plus64MiB durable metadata and unchanged8GiB reserve/16MiB safety;90s diagnostic only.' if diagnostic else 'Measured30-case cold bytes are already staged; remaining declared caps are additional to unchanged8GiB reserve and16MiB safety. Browser raw is a streaming bound, not a second copy.'),
        start_gate='Root owns actual execution and records the authorized argv; preparation, source, course, retention, cold audit, and owner CPU are revalidated before launch.',
        g4='Incomplete until original owner/browser originals and the bounded independent G4 reader pass.')
    write_new(output/'g4-preparation.json',result)
    return result

def publish_closed_inputs(output,*,resources_closed,owner_exited):
    """Owner/launcher cleanup and gzip EOF precede validator terminal reads."""
    pins.need(resources_closed is True and owner_exited is True,'original_inputs_not_closed')
    from teleop_v2.rolling_evidence import atomic
    output=Path(output)
    names=('resources.jsonl.gz','runtime/preview-result.json','browser/browser-result.json')
    rows={name:dict(bytes=(output/name).stat().st_size,sha256=pins.digest(output/name)) for name in names}
    marker=dict(schema='rolling-inputs-closed-v1',original_ns=time.monotonic_ns(),files=rows)
    atomic(output/'rolling-evidence/inputs-closed.json',marker)
    return marker


def run(*,candidate,minimal,output,owner_cpu):
    candidate=Path(candidate).resolve();minimal=Path(minimal).resolve();output=Path(output).resolve()
    preparation=json.loads((output/'g4-preparation.json').read_text())
    pins.need(type(owner_cpu) is int and owner_cpu==preparation.get('owner_cpu'),
        'explicit_owner_cpu_must_match_preparation')
    pins.need(preparation.get('motion_seconds')==(90 if preparation.get('diagnostic_seconds')==90 else 7200) and
        preparation.get('browser_source_target_seconds')==(90 if preparation.get('diagnostic_seconds')==90 else 7210) and
        preparation.get('owner_session_seconds')==7350,'exact_frozen_g4_runner_durations_required')
    node=preparation['node_executable'];node_path=Path(node['invoked_path'])
    real_node=pins.verify(node['resolved_file'])
    pins.need(node_path.is_file() and os.access(node_path,os.X_OK) and
        node_path.resolve(strict=True)==real_node,'invoked_and_resolved_node_identity_changed')
    pins.need(pins.reference(output/'source-before.json')==preparation['source_before'] and
        pins.reference(output/'g4-course.json')==preparation['course'] and
        pins.reference(output/'storage-preflight.json')==preparation['preflight'] and
        pins.reference(output/'runtime-identity-before.json')==preparation['runtime_identity_before'],
        'prepared_g4_inputs_changed')
    before=json.loads((output/'source-before.json').read_text())
    identity=load_pinned_runtime_identity(output/'runtime-identity-before.json',
        preparation['runtime_identity_before'])
    retention_path=Path(preparation['retention']['path']);retention_sha=preparation['retention']['sha256']
    course_path=Path(preparation['course']['path'])
    diagnostic=preparation.get('diagnostic_seconds')==90
    python=runner_python()
    env=route.environment()
    browser_dependencies=complete_browser_dependency_binding(env,minimal)
    pins.need(browser_dependencies==preparation.get('browser_dependencies'),
        'effective_browser_dependency_identity_changed')
    vendor_root=Path(preparation['browser_assets']['vendor_root']).resolve(strict=True)
    assets,current_asset_identity=load_served_assets(candidate,vendor_root)
    pins.need(len(assets)==preparation['browser_assets']['count'] and
        sorted(assets)==preparation['browser_assets']['routes'] and
        current_asset_identity==preparation['browser_assets']['route_identity'],
        'prepared_browser_asset_or_client_bundle_identity_changed')
    pins.need(preparation['owner_argv']==owner_argv(python=python,minimal=minimal,candidate=candidate,
        retention_path=retention_path,retention_sha=retention_sha,output=output,
        owner_cpu=owner_cpu,course_path=course_path),'prepared_owner_argv_exact')
    pins.need(preparation['browser_argv']==browser_argv(node=node_path.as_posix(),minimal=minimal,
        output=output,course_path=course_path,retention_path=retention_path,
        retention_sha=retention_sha,candidate=candidate,diagnostic=diagnostic),'prepared_browser_argv_exact')
    route.unchanged(before)
    pins.need(route.runtime_identity()==identity,'runtime_dependency_identity_changed')
    # Recheck current free space after cold staging immediately before launch.
    cold=json.loads(Path(preparation['cold_audit']['path']).read_text()) if not diagnostic else None
    storage=(g4.storage_preflight(output.parent,g4.load_retention(retention_path,retention_sha)) if diagnostic else g4.verify_campaign_retention(retention_path,retention_sha,cold,storage_path=output.parent))
    write_new(output/'storage-preflight-before-run.json',storage)
    browser_env=browser_child_environment(env,browser_dependencies)
    online=g4.load_retention(retention_path,retention_sha).get('retention_mode')=='rolling60'
    validator=None
    owner=browser=None;logs=[];started=time.monotonic_ns();result={
        'schema':'minimal-g4-execution-v1','task_id':TASK_ID,'admission':False,
        'g4':'Incomplete','preparation':pins.reference(output/'g4-preparation.json'),
        'owner_cpu':owner_cpu,'node_executable':preparation['node_executable'],
        'browser_dependencies':browser_dependencies,
        'expected_client_bundle':current_asset_identity['client_bundle'],
        'resource_observations':0}
    try:
        owner_log=(output/'owner.log').open('x');logs.append(owner_log)
        owner=subprocess.Popen(preparation['owner_argv'],cwd=output,env=env,stdout=owner_log,stderr=subprocess.STDOUT)
        if online:
            validator_log=(output/'g4-online-reader.log').open('x');logs.append(validator_log)
            validator=subprocess.Popen([python,'-B',str(minimal/'read_g4_campaign.py'),str(output/'runtime'),'--candidate',str(candidate),'--course',str(course_path),'--browser',str(output/'browser'),'--resources',str(output/'resources.jsonl.gz'),'--output',str(output/'g4-readback.json'),'--online',*(['--diagnostic'] if diagnostic else [])],env=env,stdout=validator_log,stderr=subprocess.STDOUT)
        ready=route.wait_file(output/'runtime/ready.json',owner,20)
        owner_start=json.loads((output/'runtime/owner-start.json').read_text())
        pins.need(owner.poll() is None,'owner_exited_before_browser_launch')
        browser_log=(output/'browser.log').open('x');logs.append(browser_log)
        browser=subprocess.Popen(preparation['browser_argv'],cwd=output,env=browser_env,stdout=browser_log,stderr=subprocess.STDOUT)
        deadline=time.monotonic()+(150 if diagnostic else 7320)
        course=json.loads((output/'g4-course.json').read_text());limits=course['resource_bounds']
        with gzip.open(output/'resources.jsonl.gz','xt',compresslevel=1) as resources:
            def record_sample(seeds):
                if online:
                    pins.need(not (output/'rolling-evidence/failure.json').exists() and validator.poll() is None,'independent_rolling_validator_failed')
                    seeds=(*seeds,validator.pid)
                row=resource_snapshot(seeds)
                resources.write(json.dumps(row,separators=(',',':'))+'\n')
                validate_resource_sample(row,limits)
            cadence={}
            browser_observations=wait_until_exit(browser,deadline=deadline,
                sample=lambda:record_sample((owner_start['owner_pid'],browser.pid)),
                max_observations=7321,deadline_reason='browser_source_driver_exceeded_7320s',cadence=cadence)
            result['browser_returncode']=browser.returncode
            result['browser_result']=pins.reference(output/'browser/browser-result.json')
            owner_observations=0
            if browser.returncode==0:
                browser_receipt=json.loads((output/'browser/browser-result.json').read_text())
                pins.need(browser_receipt.get('verdict')==('Pass diagnostic stimulus only' if diagnostic else 'Pass browser stimulus only'),
                    'complete_original_browser_result_required')
                result['client_bundle_observation']=verify_client_bundle_observation(
                    browser_receipt,current_asset_identity['client_bundle'])
                if diagnostic:
                    result['owner_cleanup']=cleanup_owner(owner,output/'runtime',minimal)
                    result['owner_shutdown_mode']='diagnostic_owned_cleanup'
                else:
                    natural_deadline_ns=owner_wait_deadline_ns(ready,preparation['owner_session_seconds'])
                    result['owner_natural_deadline_ns']=ready['original_ns']+int(
                        preparation['owner_session_seconds']*1_000_000_000)
                    result['owner_wait_deadline_ns']=natural_deadline_ns
                    natural_deadline=(natural_deadline_ns-time.monotonic_ns())/1_000_000_000+time.monotonic()
                    owner_observations=wait_until_exit(owner,deadline=natural_deadline,
                        sample=lambda:record_sample((owner_start['owner_pid'],)),
                        max_observations=g4.RESOURCE_ROW_MAX,
                        deadline_reason='owner_natural_7350s_deadline_exceeded',cadence=cadence)
                    exited_ns=time.monotonic_ns()
                    verify_natural_owner_exit(ready,exited_ns,preparation['owner_session_seconds'])
                    result['owner_exit_ns']=exited_ns
                    result['owner_shutdown_mode']='natural_exit'
            result['resource_observations']=browser_observations+owner_observations
            pins.need(result['resource_observations']<=g4.RESOURCE_ROW_MAX,'bounded_total_original_resource_observations')
    except BaseException as error:
        result['error']=type(error).__name__+': '+str(error)
        if online:
            from teleop_v2.rolling_evidence import freeze
            freeze(output/'rolling-evidence',result['error'])
    finally:
        result['browser_cleanup']=route.terminate(browser)
        if owner is not None:
            try:
                result['owner_cleanup']=cleanup_owner(owner,output/'runtime',minimal)
                result['owner_returncode']=result['owner_cleanup']['returncode']
                if result.get('owner_shutdown_mode')!='natural_exit' and result['owner_cleanup']['mode']!='already_exited':
                    result['owner_shutdown_mode']=result['owner_cleanup']['mode']
            except BaseException as error:result['owner_cleanup_error']=repr(error)
        if online and validator is not None:
            if not result.get('error') and not result.get('owner_cleanup_error') and result.get('browser_returncode')==0:
                try:result['closed_inputs']=publish_closed_inputs(output,resources_closed=bool('resources' in locals() and resources.closed),owner_exited=owner.poll() is not None)
                except Exception as error:
                    result['inputs_close_error']=repr(error)
                    from teleop_v2.rolling_evidence import freeze
                    freeze(output/'rolling-evidence',repr(error))
            try:result["online_validator_returncode"]=validator.wait(timeout=60)
            except subprocess.TimeoutExpired:result["online_validator_cleanup"]=route.terminate(validator)
        for stream in logs:stream.close()
    cleanup_failure=None
    if owner is not None:
        try:result['owned_cleanup']=route.cleanup_originals(output/'runtime')
        except BaseException as error:
            cleanup_failure=error;result['owned_cleanup_error']=type(error).__name__+': '+str(error)
    try:
        pins.need(owner is not None and browser is not None and result.get('browser_returncode')==0
            and not result.get('error') and not result.get('owner_cleanup_error'),'G4_browser_or_owner_execution_failed')
        route.unchanged(before)
        pins.need(node_path.resolve(strict=True)==real_node,'resolved_node_path_changed_after_run')
        pins.need(complete_browser_dependency_binding(route.environment(),minimal)==browser_dependencies,
            'effective_browser_dependency_identity_changed_after_run')
        route.unchanged(before)
        _,after_asset_identity=load_served_assets(candidate,vendor_root)
        pins.need(after_asset_identity==current_asset_identity,'served_browser_asset_identity_changed_after_run')
        pins.need(route.runtime_identity()==identity,'runtime_dependency_identity_changed_after_run')
        result['source_unchanged']=True
        if cleanup_failure is not None:raise cleanup_failure
        if online:
            code=result.get('online_validator_returncode',1)
        else:
            reader_log=(output/'g4-reader.log').open('x')
            try:
                code=subprocess.run([python,'-B',str(minimal/'read_g4_campaign.py'),str(output/'runtime'),
                    '--candidate',str(candidate),'--course',str(output/'g4-course.json'),
                '--browser',str(output/'browser'),'--resources',str(output/'resources.jsonl.gz'),
                    '--output',str(output/'g4-readback.json'),*(['--diagnostic'] if diagnostic else [])],env=env,stdout=reader_log,
                    stderr=subprocess.STDOUT,timeout=2700,check=False).returncode
            finally:reader_log.close()
        result['reader_returncode']=code
        pins.need(code==0,'bounded_independent_g4_original_reader_failed')
        result['reader']=pins.reference(output/'g4-readback.json')
        result['scoped_pass']=True
        result['g4']='Not admitted;90s recording diagnostic only' if diagnostic else 'Pass scoped G4 rolling evidence; root review/admission still required' if online else 'Pass scoped G4 originals; root review/admission still required'
    except BaseException as error:
        result['readback_error']=type(error).__name__+': '+str(error);result['scoped_pass']=False
    result['finished_ns']=time.monotonic_ns();result['wall_s']=(result['finished_ns']-started)/1e9
    result['browser_source_target_seconds']=90 if diagnostic else 7210;result['owner_session_seconds']=7350;result['diagnostic_seconds']=90 if diagnostic else None
    write_new(output/'g4-runner-result.json',result)
    return result

def main():
    parser=argparse.ArgumentParser(description=__doc__);sub=parser.add_subparsers(dest='mode',required=True)
    p=sub.add_parser('prepare')
    for name in ('candidate','minimal','output'):p.add_argument('--'+name,required=True)
    p.add_argument('--cold-audit')
    p.add_argument('--owner-cpu',type=int,required=True)
    p.add_argument('--rolling',action='store_true')
    p.add_argument('--diagnostic',action='store_true')
    r=sub.add_parser('run')
    for name in ('candidate','minimal','output'):r.add_argument('--'+name,required=True)
    r.add_argument('--owner-cpu',type=int,required=True)
    args=parser.parse_args()
    result=(prepare(candidate=args.candidate,minimal=args.minimal,cold_audit=args.cold_audit,
        output=args.output,owner_cpu=args.owner_cpu,rolling=args.rolling,diagnostic=args.diagnostic) if args.mode=='prepare' else
        run(candidate=args.candidate,minimal=args.minimal,output=args.output,owner_cpu=args.owner_cpu))
    print(json.dumps({k:result.get(k) for k in ('schema','g4','motion_seconds','browser_source_target_seconds',
        'owner_session_seconds','scoped_pass')}))
    return int(not result.get('scoped_pass',True))

if __name__=='__main__':raise SystemExit(main())
