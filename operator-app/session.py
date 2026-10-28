"""Prospective operator session. No trial timer in operator mode, MuJoCo only."""
from pathlib import Path
import argparse,fcntl,json,os,sys,time,signal,traceback,pickle,subprocess,resource,threading,ctypes,hashlib
from dataclasses import asdict,is_dataclass
ROOT=Path(__file__).resolve().parents[1];CANDIDATE=ROOT/'neck-follow/candidate';sys.path[:0]=[str(CANDIDATE/'src'),str(CANDIDATE/'tools')]
from teleop_v2.lifetime import ensure_owned_scope
from teleop_v2.runtime import SimulationRuntime
from teleop_v2.body_runtime import create_body_runtime
from body_entry import load_configuration,validate_manifest,modes,shutdown_rest,shutdown_deadline_ns,validate_launch_mode,motion_guard_binding
from body_recording import StreamBodySubsteps,StreamBodyTrace
from teleop_v2.model import SimulationProfile
from teleop_v2 import journal_retention
from teleop_v2.stream_recording import StreamingRecorder
from teleop_v2.camera_mount import HEAD_MOUNT
from teleop_v2.evidence import source_manifest,digest
from owner_heap import FrozenHistory,configure_history_recorder,StartupHeap
from native_route import NativeRoute
from browser_actions import BrowserActions
from operator_view import OperatorView,browser_assets
from session_data import SessionData
from recording import StreamTrace,StreamSubsteps,GCAudit
from evidence_json import json_value

def main():
 p=argparse.ArgumentParser();p.add_argument('--input-manifest',type=Path);p.add_argument('--output',type=Path,required=True);p.add_argument('--profile',type=Path,default=CANDIDATE/'profiles/neck-following.json');p.add_argument('--test-seconds',type=int);p.add_argument('--placement',choices=['natural','split-owner-core','split-owner-core-inherited-threads','owner-core'],default='natural');p.add_argument('--owner-cpu',type=int,default=6);p.add_argument('--gc-audit',action='store_true');p.add_argument('--realtime',action='store_true');p.add_argument('--scheduling-audit',action='store_true');p.add_argument('--input-manifest-sha256');p.add_argument('--body-configuration',type=Path);p.add_argument('--attended-body-preview',action='store_true');a=p.parse_args()
 if a.test_seconds is not None and not 10<=a.test_seconds<=145:raise ValueError('finite_app_test_10_to_145_seconds')
 # A persistent unqualified body preview is explicit and parent-bound below.
 body_configuration=None if a.body_configuration is None else load_configuration(a.body_configuration,a.profile)
 scope=ensure_owned_scope();assert scope is not None and os.environ.get('OPENBLAS_NUM_THREADS')=='1'
 launch_mode=validate_launch_mode(a.body_configuration,a.test_seconds,a.attended_body_preview,scope)
 lock=(ROOT/'.qualification-cpu.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 out=a.output.resolve();out.mkdir(parents=True,exist_ok=False)
 def save(name,value):(out/name).write_text(json.dumps(value,indent=2,default=json_value,allow_nan=False)+'\n')
 input_manifest=None;startup_verification=None
 admission_policy=json.loads(a.profile.read_text()).get('startup_integrity_policy')
 if a.input_manifest is not None:
  from input_pins import verify,AdmissionVerification,ADMISSION_POLICY
  raw_manifest=a.input_manifest.read_bytes();input_manifest=json.loads(raw_manifest)
  if admission_policy is not None:
   if (admission_policy!=ADMISSION_POLICY or input_manifest.get('startup_integrity_policy')!=admission_policy
       or a.input_manifest_sha256!=hashlib.sha256(raw_manifest).hexdigest()):raise ValueError('exact_startup_integrity_manifest_required')
   startup_verification=AdmissionVerification(input_manifest)
  elif verify(input_manifest):raise RuntimeError('runtime_input_pins_changed')
 elif admission_policy is not None:raise ValueError('original_admission_integrity_manifest_required')
 if body_configuration is not None:validate_manifest(a.body_configuration,body_configuration,input_manifest)
 before=source_manifest(CANDIDATE);profile_sha=digest(a.profile);save('source-before.json',before)
 entry_pins={str(p.resolve()):digest(p)for p in Path(__file__).resolve().parent.iterdir()if p.is_file()and p.suffix in('.py','.mjs')}
 if body_configuration is not None:
  from body_entry import required_inputs
  entry_pins.update({str(p):digest(p)for p in required_inputs(a.body_configuration,body_configuration)})
 if a.input_manifest is not None:entry_pins[str(a.input_manifest)]=digest(a.input_manifest)
 save('entry-pins.json',entry_pins)
 save('options.json',dict(launch_mode=launch_mode,body_configuration=None if body_configuration is None else body_configuration.identity,profile=str(a.profile),profile_sha256=profile_sha,test_seconds=a.test_seconds,placement=a.placement,realtime=a.realtime,scheduling_audit=a.scheduling_audit,gc_audit=a.gc_audit,input_manifest=None if a.input_manifest is None else str(a.input_manifest),input_manifest_sha256=None if a.input_manifest is None else digest(a.input_manifest),scope='Prospective actual MuJoCo operator app; not selected or fully qualified. No periodic owner renewal.'))
 runtime=data=recorder=trace=route=view=actions=affinity=gc_audit=prior_scheduler=prior_owner_affinity=journals=call_timing=pacer=cycle_terminal_stream=core_cookie=None;stop=False;requested=None;rows=None;substeps=None;closed={};error=None;first_tick=None;last_tick=None;max_owner=0;cycles=0
 def request_stop(signum,frame):
  nonlocal stop,requested
  stop=True;requested='signal_'+str(signum)
 signal.signal(signal.SIGTERM,request_stop);signal.signal(signal.SIGINT,request_stop)
 try:
  selected_profile=SimulationProfile.load(a.profile)
  if selected_profile.raw.get('operator_audit_retention_policy')==journal_retention.POLICY:journals=journal_retention.configure(out/'journal-archive',threadless_registration=selected_profile.raw.get('owner_ipc_policy')=='shared_frames_without_owner_feeders_v1',ring_capacity=selected_profile.raw.get('operator_journal_ring_capacity',64))
  recorder=StreamingRecorder(out/'originals');configure_history_recorder(recorder)
  from teleop_v2.owner_pacing import validate as paced_profile,OwnerPacer
  if paced_profile(selected_profile.raw):
   from teleop_v2.timing_policy import timing_limits,motor_off_budget,BODY_TIMING_REVISIONS
   limits=timing_limits(selected_profile.raw)
   pacing_revision=({'timing_revision_sha256':selected_profile.raw['owner_work_revision_sha256']}if selected_profile.raw.get('owner_work_revision_sha256')in BODY_TIMING_REVISIONS else{})
   pacer=OwnerPacer(limits['period_ns'],limits['start_gap_ns'],selected_profile.raw['owner_cpu_limit_ppm'],burst_cpu_ns=selected_profile.raw.get('owner_cpu_burst_ns',0),motor_off_budget_ns=motor_off_budget(selected_profile.raw),**pacing_revision)
   cycle_terminal_stream=recorder.stream('owner-cycle-complete',dict(encoding='owned-pickle5',scope='Full regular cycle work after owner-row capture, before bounded terminal diagnostic offer; pacing wait is separate.'))
  rows=FrozenHistory(max_records=5000,max_record_bytes=16384,max_total_bytes=83_886_080,name='owner-cycles')
  trace=(StreamBodyTrace if body_configuration is not None else StreamTrace)(recorder,out/'diagnostics')
  trace.incidents.prepare_feeders(disarmed=True)
  initial=json.loads((ROOT/'qualification/evidence/numerics-20261016-equilibrium-diagnostic/equilibrium-initial-condition.json').read_text())['qpos']
  from uuid import uuid4
  preflight_ref=None
  if body_configuration is None and selected_profile.raw.get('neck_preflight_policy')is not None:
   if input_manifest is None:raise ValueError('pinned_static_neck_manifest_required')
   from teleop_v2.neck_preflight import reference_for_profile
   preflight_ref=reference_for_profile(selected_profile.raw,input_manifest)
  if body_configuration is not None:
   runtime=create_body_runtime(body_configuration,motion_guard=motion_guard_binding(a.body_configuration,body_configuration),trace=trace,source_clock_epoch='browser-'+uuid4().hex,worker_archive_dir=out/'worker-archive')
   assert runtime.qualified is False
  else:
   runtime=SimulationRuntime(profile_path=a.profile,initial_qpos=initial,trace=trace,controller_mode='velocity_feedforward',motion_policy='resolved_rate_regression_v1',planning_policy='serialized_fair_v1',source_clock_epoch='browser-'+uuid4().hex,worker_archive_dir=out/'worker-archive',neck_preflight_reference=preflight_ref)
   assert runtime.profile_admitted
  for worker in list(runtime.workers.values())+([runtime.neck.worker]if runtime.neck is not None else[]):
   if not worker.ready.wait(15):raise TimeoutError('planner_startup')
  s=runtime.supervisor;now=time.monotonic_ns();assert s.connect('operator','operator-'+uuid4().hex,now,authenticated=True)
  route=NativeRoute(runtime,out/'transport',decoded_rgb=True,browser_clock_epoch=s.source_clock_epoch)
  actions=BrowserActions(runtime,route)
  if not route.transport.ready.wait(10):raise TimeoutError('native_control_startup')
  assets=browser_assets(CANDIDATE,vendor_root=ROOT/'operator/preview/node_modules/three/build')
  view=OperatorView(route.transport.claim_decoded_rgb_receiver(),assets,dict(model=runtime.model.identity,mount=route.camera_mount,profile=route.render.profile.identity),control=dict(bootstrap=actions.bootstrap,endpoint=route.transport.claim_operator_endpoint()),**(dict(image_detail_directory=route.transport.output/"image-detail"/"operator")if "operator_image_detail"in runtime.profile.raw else{}))
  data=SessionData(runtime,route,actions,view,out/'session-data',assets)
  if startup_verification is not None:
   save('startup-integrity.json',startup_verification.finish())
   if digest(a.input_manifest)!=a.input_manifest_sha256:raise ValueError('startup_integrity_manifest_changed')
  substeps=StreamBodySubsteps(runtime,recorder)if body_configuration is not None else StreamSubsteps(runtime,recorder);heap=StartupHeap('frozen-startup',thread_switch_interval_ns=250_000);heap.prepare(disarmed=True)
  if selected_profile.raw.get('owner_smt_policy')is not None:
   if a.placement!='split-owner-core-inherited-threads'or not a.realtime:raise ValueError('declared_smt_placement_and_realtime_required')
   from teleop_v2.core_scheduling import OwnedCoreCookie
   core_cookie=OwnedCoreCookie(a.owner_cpu);core_cookie.prepare(disarmed=not s.calibrated and not any(c.grabbed for c in s.channels.values()))
  if a.placement in ('split-owner-core','split-owner-core-inherited-threads'):
   from qualification_affinity import QualificationAffinity
   affinity=QualificationAffinity(a.placement,owner_cpu=a.owner_cpu,recovery_thread_id=data.data_executor.thread.native_id);affinity.apply(disarmed=True)
  elif a.placement=='owner-core':
   assert scope.owner_pid==os.getpid()and threading.get_native_id()==os.getpid()
   prior_owner_affinity=os.sched_getaffinity(0)
   if a.owner_cpu not in prior_owner_affinity:raise RuntimeError('declared_owner_core_unavailable')
   os.sched_setaffinity(0,{a.owner_cpu})
   if os.sched_getaffinity(0)!={a.owner_cpu}:raise RuntimeError('owner_core_not_applied')
   save('owner-affinity.json',dict(pid=os.getpid(),prior=sorted(prior_owner_affinity),applied=[a.owner_cpu],scope='Only managed owner main thread. Auxiliary masks unchanged; no exclusive-core claim.'))
  if a.realtime:
   assert scope.owner_pid==os.getpid()
   prior_scheduler=(os.sched_getscheduler(0),os.sched_getparam(0))
   if prior_scheduler[0]!=os.SCHED_OTHER or prior_scheduler[1].sched_priority!=0:raise RuntimeError('fresh_normal_owner_scheduler_required')
   applied=subprocess.run(['/usr/bin/sudo','-n','/usr/bin/chrt','-R','-f','-p','10',str(os.getpid())],capture_output=True,timeout=2)
   if applied.returncode or os.sched_getscheduler(0)!=(os.SCHED_FIFO|os.SCHED_RESET_ON_FORK)or os.sched_getparam(0).sched_priority!=10:
    raise RuntimeError('owned_owner_realtime_unavailable')
   save('scheduling.json',dict(pid=os.getpid(),cgroup=scope.cgroup,applied_ns=time.monotonic_ns(),previous_policy=prior_scheduler[0],previous_priority=prior_scheduler[1].sched_priority,applied_policy='SCHED_FIFO|SCHED_RESET_ON_FORK',priority=10,scope='Only this managed candidate owner main thread; default new threads/processes reset to normal priority, verified separately. No host or unrelated process settings. Restored before teardown.'))
  if core_cookie is not None:core_cookie.activate(disarmed=not s.calibrated and not any(c.grabbed for c in s.channels.values()))
  if a.gc_audit:gc_audit=GCAudit(recorder)
  if a.scheduling_audit:
   from timing_observer import OwnerCallTiming
   call_timing=OwnerCallTiming([(data,'poll','session_poll'),(data,'feedback','feedback'),(route,'poll','native_route_poll'),(route.transport,'poll','native_transport_poll'),(route.render,'offer','rgb_scene_offer'),(actions,'pump','action_pump'),(actions.dispatcher,'dispatch_parsed','action_dispatch'),(route,'record','native_route_record'),(trace,'record','runtime_event_record')])
  if a.scheduling_audit:save('threads-start.json',[dict(name=t.name,native_id=t.native_id,policy=None if t.native_id is None else os.sched_getscheduler(t.native_id))for t in threading.enumerate()])
  save('ready.json',dict(at_ns=time.monotonic_ns(),pid=os.getpid(),model=runtime.model.identity,profile_sha256=profile_sha,body_configuration=None if body_configuration is None else body_configuration.identity,qualified=False if body_configuration is not None else runtime.profile_admitted,neck_enabled=body_configuration is not None or runtime.neck is not None,owner_open_fds=len(list(Path('/proc/self/fd').iterdir())),url='http://localhost:17890/'))
  cpu_id=ctypes.PyDLL(None).sched_getcpu if a.scheduling_audit else None
  next_tick=first_tick=time.monotonic_ns();shutdown_started=None
  while True:
   now=time.monotonic_ns()
   if now<next_tick:time.sleep((next_tick-now)/1e9)
   started=time.monotonic_ns();cycle_cpu_started=time.thread_time_ns();cpu_before=None if cpu_id is None else cpu_id();usage_before=resource.getrusage(resource.RUSAGE_THREAD)if a.scheduling_audit else None;process_before=resource.getrusage(resource.RUSAGE_SELF)if a.scheduling_audit else None;next_tick+=runtime.period_ns
   if a.test_seconds is not None and started-first_tick>=a.test_seconds*1_000_000_000:stop=True;requested=requested or 'finite_test_complete'
   if call_timing is not None:call_timing.begin()
   if gc_audit is not None and not gc_audit.drain():stop=True;requested=requested or 'gc_audit_unhealthy'
   if not recorder.healthy(started):stop=True;requested=requested or 'recorder_unhealthy'
   if core_cookie is not None and not core_cookie.healthy():
    runtime.external_fault('owner_core_cookie_or_keeper',time.monotonic_ns());stop=True;requested=requested or 'owner_core_cookie_unhealthy'
   if selected_profile.raw.get('planner_archive_policy')is not None:
    archives=[worker.archive for worker in list(runtime.workers.values())+([runtime.neck.worker]if runtime.neck is not None else[])if worker.archive is not None]
    archive_bytes=sum(archive.storage_bytes for archive in archives)
    archive_failed=any(archive.health.value<0 or archive.health.value>1 or any(row['offer_drops'].value or row['retention_drops'].value for row in archive.counts)for archive in archives)
    if archive_failed or recorder.ring.load(32)+(0 if journals is None else journals.total.value)+archive_bytes>=6*1024**3:
     runtime.external_fault('planner_archive_or_combined_storage_budget',time.monotonic_ns());stop=True;requested=requested or 'planner_archive_unhealthy'
   if journals is not None and(not journals.healthy()or recorder.ring.load(32)+journals.total.value>=6*1024**3):
    runtime.external_fault('diagnostic_journal_or_total_budget',time.monotonic_ns());stop=True;requested=requested or 'journal_unhealthy'
   if stop and shutdown_started is None:
    shutdown_started=started;runtime.supervisor.stop('operator-app-close','operator',runtime.supervisor.session_epoch,time.monotonic_ns())
   data.poll(time.monotonic_ns())
   o=runtime.step(owner_started_ns=started,**(dict(control_ingress=data.poll_controls,health_ingress=data.poll_health)if body_configuration is not None else{}))
   data.feedback()
   last_tick=o.sample_ns;cycles+=1;max_owner=max(max_owner,time.monotonic_ns()-started)
   usage_after=resource.getrusage(resource.RUSAGE_THREAD)if a.scheduling_audit else None
   process_after=resource.getrusage(resource.RUSAGE_SELF)if a.scheduling_audit else None
   row=dict(started_ns=started,original_ns=o.sample_ns,sim_time=o.simulation_time_s,label=runtime.status_label if body_configuration is not None else s.status_label,healthy=s.healthy,focused=s.focused,clock_valid=s.clock_valid,blockers=s.blockers,
    session=s.session_epoch,source_clock=s.source_clock_epoch,recovery_phase=data.phase,stopped=s.stop_latched,calibrated=s.calibrated,guard_latches=sorted(runtime._guard_latched),commits=dict(runtime.stats['arm_commits']),
    reasons={side:s.channels[side].reason for side in ('left','right')},modes=modes(runtime),owner_elapsed_ns=time.monotonic_ns()-started)
   if runtime.neck is not None:row['neck']=dict(stats=dict(runtime.neck.stats),mode=runtime.neck.reference.mode,position=o.qpos[runtime.neck.geometry.qids].tolist(),reference=runtime.neck.reference.state.position.tolist())
   if usage_before is not None:
    row['call_timing']=call_timing.snapshot()
    row['scheduling_audit']={key:getattr(usage_after,key)-getattr(usage_before,key)for key in('ru_majflt','ru_minflt','ru_nvcsw','ru_nivcsw','ru_inblock','ru_oublock','ru_utime','ru_stime')}
    row['scheduling_audit'].update(cpu_before=cpu_before,cpu_after=cpu_id())
    row['scheduling_audit']['process_cpu_s']=process_after.ru_utime-process_before.ru_utime+process_after.ru_stime-process_before.ru_stime
   rows.append(row)
   if pacer is not None:
    cpu_used=time.thread_time_ns()-cycle_cpu_started;completed=time.monotonic_ns();terminal=pacer.complete(started,completed,cpu_used,motor_off_passive=getattr(runtime,'last_cycle_motor_off_passive',False));next_tick=terminal['next_start_ns']
    recorder.offer(cycle_terminal_stream,pickle.dumps(terminal,protocol=5))
    if terminal['capacity_exceeded']:
     runtime.external_fault('owner_cpu_capacity',time.monotonic_ns());stop=True;requested=requested or 'owner_cpu_capacity'
   if shutdown_started is not None:
    # Teardown measures physical rest using the trusted local plant clock.
    # A browser with no clock proof cannot prevent orderly idle shutdown.
    if shutdown_rest(runtime,o):break
    if started-shutdown_started>shutdown_deadline_ns(runtime):raise TimeoutError('operator_close_measured_rest_deadline')
  closed['heap']=heap.close()
 except BaseException as exc:error=repr(exc);save('error.json',dict(error=error,traceback=traceback.format_exc()))
 finally:
  if startup_verification is not None:closed['startup_integrity']=startup_verification.close()
  if call_timing is not None:call_timing.close()
  if runtime is not None and getattr(runtime.plant,'observed_stages',None)is not None:
   pipeline=runtime.plant.observed_stages;closed['physics_pipeline']=dict(policy='post_observation_position_velocity_reuse_v1',reused=pipeline.reused,full=pipeline.full)
  if a.scheduling_audit:
   threads=[]
   for t in threading.enumerate():
    try:threads.append(dict(name=t.name,native_id=t.native_id,policy=None if t.native_id is None else os.sched_getscheduler(t.native_id)))
    except ProcessLookupError:threads.append(dict(name=t.name,native_id=t.native_id,exited_during_snapshot=True))
   save('threads-end.json',threads)
  if core_cookie is not None:
   try:closed['core_cookie']=core_cookie.restore()
   except BaseException as exc:closed['core_cookie']=dict(error=repr(exc));error=error or 'core_cookie_restore_failed'
  if prior_scheduler is not None:
   try:
    active=os.sched_getscheduler(0);reset=subprocess.run(['/usr/bin/sudo','-n','/usr/bin/chrt','-o','-p','0',str(os.getpid())],capture_output=True,timeout=2)
    restored=reset.returncode==0 and os.sched_getscheduler(0)==prior_scheduler[0]and os.sched_getparam(0).sched_priority==prior_scheduler[1].sched_priority
    closed['scheduling']=dict(restored=restored,unchanged_at_close=active==(os.SCHED_FIFO|os.SCHED_RESET_ON_FORK))
    if not restored:error=error or 'owner_scheduling_restore_failed'
   except (OSError,subprocess.SubprocessError) as exc:
    # Lower priority locally even if the privileged exact-flag reset failed.
    # Keeping RESET_ON_FORK is safe, but is not an exact restoration receipt.
    try:os.sched_setscheduler(0,os.SCHED_OTHER|os.SCHED_RESET_ON_FORK,os.sched_param(0))
    except OSError:pass
    closed['scheduling']=dict(restored=False,error=repr(exc));error=error or 'owner_scheduling_restore_failed'
  if prior_owner_affinity is not None:
   held=os.sched_getaffinity(0)=={a.owner_cpu};os.sched_setaffinity(0,prior_owner_affinity);closed['owner_affinity']=dict(unchanged_at_close=held,restored=os.sched_getaffinity(0)==prior_owner_affinity)
  if gc_audit is not None:
   try:closed['gc_audit']=gc_audit.close()
   except Exception as exc:closed['gc_audit']=dict(error=repr(exc),drained=False)
   if not closed['gc_audit']['drained']:error=error or 'gc_audit_incomplete'
  if affinity is not None:closed['placement']=affinity.close()
  if core_cookie is not None:closed['core_cookie']=core_cookie.close()
  if data is None:
   for name,part in [('unbound_view',view),('unbound_route',route)]:
    if part is not None:
     try:closed[name]=part.close()
     except BaseException as exc:closed[name]=dict(error=repr(exc));error=error or repr(exc)
  for name,part in [('session_data',data),('runtime',runtime),('trace',trace)]:
   if part is not None:
    try:closed[name]=part.close()
    except BaseException as exc:closed[name]=dict(error=repr(exc));error=error or repr(exc)
  if rows is not None:save('owner-window.json',dict(rows=list(rows),receipt=rows.receipt()))
  if substeps is not None:save('substep-retention.json',dict(samples=substeps.count,drops=substeps.drops))
  if journals is not None:
   try:
    closed['journal_archive']=journal_retention.finish()
    if recorder is not None:
     stream=recorder.stream('journal-archive-terminal',{'encoding':'owned-pickle5'});recorder.offer(stream,pickle.dumps(closed['journal_archive'],protocol=5))
   except BaseException as exc:closed['journal_archive']=dict(error=repr(exc));error=error or repr(exc)
  if recorder is not None:closed['recorder']=recorder.close()
  after=source_manifest(CANDIDATE);save('source-after.json',after)
  result=dict(error=error,requested_stop=requested,cycles=cycles,first_tick_ns=first_tick,last_observation_ns=last_tick,max_owner_ns=max_owner,
    guard_latches=[]if runtime is None else sorted(runtime._guard_latched),runtime_stats=None if runtime is None else runtime.stats,
    head_stats=None if runtime is None or runtime.neck is None else runtime.neck.stats,cleanup=closed,
    source_unchanged=before['source_sha256']==after['source_sha256']and before['runtime_artifacts_sha256']==after['runtime_artifacts_sha256']and digest(a.profile)==profile_sha and all(digest(Path(p))==v for p,v in entry_pins.items())and(input_manifest is None or not verify(input_manifest)))
  try:save('result.json',result)
  finally:scope.close()
 return int(error is not None or not result['source_unchanged']or not closed.get('recorder',{}).get('drained',False))
if __name__=='__main__':raise SystemExit(main())
