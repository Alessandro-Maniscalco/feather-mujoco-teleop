"""Finite local Quest/browser preview for the staged minimal MuJoCo owner."""
from pathlib import Path
import argparse, json, os, signal, subprocess, sys, tempfile, time
HERE=Path(__file__).resolve().parent
RESTART_PREVIEW = 75


def owner_recorder_capacity(retention):
    return retention['owner_ring_capacity'] if retention and retention.get('retention_mode') == 'rolling60' else 512


class ActiveOwnerProfile:
    """Diagnostic only: ten consecutive work cycles after both grabbed arms actually move."""
    limit=10
    def __init__(self,path):
        import cProfile
        self.path=Path(path);self.profile=cProfile.Profile();self.cycles=0
        self.running=False;self.trigger=None
    def begin_cycle(self,runtime):
        if self.cycles>=self.limit:return
        if self.trigger is None:
            if not runtime.plant.support_enabled:return
            if not all(runtime.supervisor.channels[n].grabbed for n in ("left","right")):return
            o=runtime.last_observation
            if not all(max(abs(float(v)) for v in o.arm_velocity[ix])>=.02 for ix in (slice(0,7),slice(7,14))):return
            from dataclasses import asdict
            self.trigger=dict(physics_revision=o.revision,sample_ns=o.sample_ns,simulation_s=o.simulation_time_s,
                measured_position=tuple(float(v) for v in o.arm_position),
                measured_velocity=tuple(float(v) for v in o.arm_velocity),
                measured_acceleration=tuple(float(v) for v in o.arm_acceleration),
                sources={n:None if runtime.arm_intents[n] is None else dict(sequence=runtime.arm_intents[n].sequence,
                    source=asdict(runtime.arm_intents[n].source),stamp=asdict(runtime.arm_intents[n].stamp)) for n in ("left","right")})
        self.profile.enable();self.running=True
    def end_cycle(self):
        if self.running:
            self.profile.disable();self.running=False;self.cycles+=1
    def close(self):
        self.end_cycle();self.profile.dump_stats(str(self.path))
        return dict(scope="Diagnostic perturbed main-thread work, excluding pacing waits; no timing admission.",
            trigger=self.trigger,profiled_cycles=self.cycles,maximum_cycles=self.limit,
            complete=self.cycles==self.limit)


def recording_quota_bytes(retention):
    default=64*1024**2
    if retention is None:return default,default
    return retention['originals_quota_bytes'],retention['journals_quota_bytes']


def rejoin_cleanup_errors(receipts):
    """Inspect defined close receipts, not unrelated diagnostic failure fields."""
    errors=[]
    for name,receipt in receipts.items():
        if isinstance(receipt,dict) and ('cleanup_error_type' in receipt or receipt.get('complete') is False):
            errors.append('data_session.'+name+':'+str(receipt))
    view=receipts.get('view') or {}
    route=receipts.get('route') or {}
    for name,receipt in (('view',view),('view.encoder',view.get('encoder') or {}),
                         ('route.render',route.get('render') or {})):
        if (receipt.get('alive') is True or receipt.get('forced') is True or
                receipt.get('exit_code') is not None and receipt.get('exit_code')!=0):
            errors.append('data_session.'+name+':process_cleanup_failed')
    for name,receipt in (('native_retirement',receipts.get('native_retirement') or {}),
                         ('route.transport',route.get('transport') or {})):
        room=receipt.get('room_cleanup') or {}
        if (receipt.get('native_forced') is True or receipt.get('server_forced') is True
                or receipt.get('owned_ports_closed') is False or room.get('outcome')=='failed'):
            errors.append('data_session.'+name+':transport_cleanup_failed')
    return errors


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--candidate',type=Path)
    p.add_argument('--latency-profile',choices=('local-v1','wan-mujoco-v1','wan-mujoco-v2'),default='local-v1',help='Explicit experimental route timing profile')
    p.add_argument('--configuration',type=Path,help='Explicit hashed diagnostic configuration; default control configuration is unchanged')
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--seconds',type=int,default=90)
    p.add_argument('--network-rejoin',action='store_true',help='Allow disarmed browser rejoin and up to 30 minutes without full recording')
    p.add_argument('--tracking-diagnostics',action='store_true',help='Sample local wrist errors and owner timing during the preview')
    p.add_argument('--headset-ipd',type=float,help='Measured headset eye separation in metres for 2:1 stereo registration')
    p.add_argument('--lan-tls',type=Path,help='Private HTTPS pairing configuration for direct Quest Wi-Fi')
    p.add_argument('--attended',action='store_true',help='Finite parent-owned development session, 10..1800 seconds; starts Disabled')
    p.add_argument('--record-qualification',action='store_true',help='Record complete originals for a finite qualification course')
    p.add_argument('--course',type=Path,help='Source course bound into the qualification manifest')
    p.add_argument('--owner-profile',type=Path,help='Diagnostic main-thread cProfile output inside this new owned output directory; no timing admission')
    p.add_argument('--owner-cpu',type=int,help='Place this owned main thread on a CPU and its auxiliaries outside that SMT core')
    p.add_argument('--feedback-plan',type=Path,help='Opt-in qualification-only single-side original feedback withholding plan')
    p.add_argument('--feedback-plan-sha256',help='Exact SHA256 of the opt-in feedback plan')
    p.add_argument('--qualification-retention',type=Path,help='Exact bounded retention declaration for a 180-second moving diagnostic')
    p.add_argument('--qualification-retention-sha256',help='SHA256 of the selected qualification retention declaration')
    p.add_argument('--attended-diagnostic-retention',type=Path,help='Exact attended-only retention profile for a 240-second manual diagnostic; default caps stay unchanged')
    p.add_argument('--attended-diagnostic-retention-sha256',help='SHA256 of the selected attended diagnostic retention profile')
    p.add_argument('--parent-unit',help=argparse.SUPPRESS)
    p.add_argument('--owner',action='store_true',help=argparse.SUPPRESS)
    a=p.parse_args()
    if a.headset_ipd is not None and (not .04<=a.headset_ipd<=.09 or a.attended or a.record_qualification):
        p.error('headset IPD must be 0.04–0.09 m in an unrecorded preview')
    network_preview=a.network_rejoin or a.lan_tls is not None
    interactive_preview = (not a.attended and not a.record_qualification
                           and a.owner_cpu is None and a.owner_profile is None)
    if network_preview and (a.attended or a.record_qualification or a.owner_cpu is not None or a.owner_profile is not None):
        p.error('network preview requires an unrecorded, unpinned session')
    macos = sys.platform == 'darwin'
    if macos and (a.attended or a.record_qualification or a.owner_cpu is not None):
        p.error('macOS supports the unrecorded simulation preview; attended and qualification runs require Linux')
    candidate=(a.candidate or HERE.parent/'neck-follow/candidate').resolve()
    if not(candidate/'src/teleop_v2').is_dir():raise ValueError('explicit_candidate_directory_required')
    from attended import retention_budget,attended_diagnostic_retention_budget,attended_diagnostic_retention_identity
    qualification_retention=retention_budget(a)
    maximum=7350 if qualification_retention is not None and qualification_retention.get('schema') in ('minimal-g4-retention-v2','minimal-g4-rolling-retention-v1','minimal-g4-diagnostic-retention-v1')else(1800 if a.attended or network_preview else 120)
    if not 10<=a.seconds<=maximum:raise ValueError('finite_preview_seconds_out_of_range')
    diagnostic_retention=attended_diagnostic_retention_budget(a)
    if qualification_retention is not None and diagnostic_retention is not None:raise ValueError('retention_profiles_are_mutually_exclusive')
    retention=a.retention_budget=qualification_retention or diagnostic_retention
    a.attended_diagnostic_retention_budget=diagnostic_retention
    retention_profile=attended_diagnostic_retention_identity(a,diagnostic_retention)
    if a.record_qualification and (a.course is None or not a.course.is_file() or a.seconds>120 and retention is None):raise ValueError('qualification_requires_course_and_at_most120_seconds_or_exact_moving_retention')
    if (a.feedback_plan is None)!=(a.feedback_plan_sha256 is None) or a.feedback_plan is not None and not a.record_qualification:raise ValueError('feedback_fault_requires_qualification_and_exact_plan_pair')
    sys.path[:0]=[str(HERE),str(candidate/'src'),str(candidate/'tools')]
    if a.parent_unit and (not a.attended or a.owner):raise ValueError('explicit_attended_parent_required')
    if a.attended and not a.owner:
        from attended import launch
        return launch(a,candidate,Path(__file__).resolve())
    if not a.owner:
        command=[sys.executable,'-B',str(Path(__file__).resolve()),'--owner',
            '--candidate',str(candidate),'--output',str(a.output.resolve()),'--seconds',str(a.seconds)]
        from attended import qualification_arguments
        command+=qualification_arguments(a)
        if a.network_rejoin:command+=['--network-rejoin']
        if a.tracking_diagnostics:command+=['--tracking-diagnostics']
        if a.headset_ipd is not None:command+=['--headset-ipd',str(a.headset_ipd)]
        if a.lan_tls is not None:command+=['--lan-tls',str(a.lan_tls.resolve())]
        output = a.output.resolve()
        while True:
            if macos:
                from macos_owner import launch
                code = launch(command, output, max_seconds=a.seconds+30)
            else:
                invocation=[sys.executable,'-B',str(candidate/'tools/run_owned.py'),
                    '--receipt-dir',str(output),'--max-seconds',str(a.seconds+30),
                    *(['--network-preview'] if network_preview else []),'--',*command]
                try:
                    code = subprocess.run(invocation).returncode
                except KeyboardInterrupt:
                    receipt=output/'service-command.json'
                    if receipt.is_file():
                        unit=json.loads(receipt.read_text())['unit']
                        from teleop_v2.lifetime import unit_name
                        token=json.loads(receipt.read_text())['scope_id']
                        if unit!=unit_name(token):raise ValueError('owned_preview_identity')
                        subprocess.run(['systemctl','--user','stop',unit],timeout=15,check=False)
                    return 130
            if code != RESTART_PREVIEW or not interactive_preview:
                return code
            output = Path(tempfile.mkdtemp(prefix='restart.', dir=a.output.resolve().parent)) / 'session'
            command[command.index('--output')+1] = str(output)
            print(f'Restarting MuJoCo preview in Disabled. Session output: {output}', flush=True)
    from teleop_v2.lifetime import ensure_owned_scope
    if ensure_owned_scope() is None:raise RuntimeError('owned_preview_service_required')
    from runtime import MinimalRuntime, configuration
    from records import MINIMAL_MOTION_POLICIES
    from pacing import CyclePacer,GCAudit
    from native_route import NativeRoute
    from browser_actions import BrowserActions
    from operator_view import OperatorView, browser_assets
    runtime=route=view=actions=data=recorder=journals=gc_audit=pacer=records=heap=affinity=profiler=feedback_hook=rolling_root=tracking_log=None;stop=False;stop_signal=None;cycles=0;rows=[];result={'stage':'functional-preview','g1_complete':False}
    def request_stop(*_):
        nonlocal stop,stop_signal
        stop=True;stop_signal=_[0] if _ else None
    signal.signal(signal.SIGTERM,request_stop);signal.signal(signal.SIGINT,request_stop)
    try:
        lan_options={}
        url='http://localhost:17890'
        if a.lan_tls is not None:
            from operator_lan import LanAccess
            lan=LanAccess.load(a.lan_tls)
            lan_options['lan']=lan
            url=lan.origin
        selected=configuration(candidate,latency_profile_name=a.latency_profile) if a.configuration is None else configuration(candidate,a.configuration,latency_profile_name=a.latency_profile)
        if a.attended or a.record_qualification:
            from teleop_v2.stream_recording import StreamingRecorder
            from teleop_v2 import journal_retention
            from owner_heap import configure_history_recorder,FrozenHistory
            owner_quota,journal_quota=recording_quota_bytes(retention)
            rolling_root=str(a.output.parent/'rolling-evidence') if retention and retention.get('retention_mode')=='rolling60' else None
            rolling_options=dict(rolling_root=rolling_root,segment_bytes=retention['segment_bytes']) if rolling_root else {}
            journals=journal_retention.configure(a.output/'journal-archive',quota_bytes=journal_quota,min_free_bytes=8*1024**3+16*1024**2,
                ring_capacity=retention['journal_ring_capacity'] if rolling_root else selected.load()[0].raw.get('operator_journal_ring_capacity',64),
                compression='raw'if retention is None else retention.get('journals_compression','raw'),**rolling_options)
            recorder=StreamingRecorder(a.output/'originals',capacity=owner_recorder_capacity(retention),quota_bytes=owner_quota,min_free_bytes=8*1024**3+16*1024**2,
                compression='raw'if retention is None else retention.get('originals_compression','raw'),**rolling_options)
            configure_history_recorder(recorder)
            rows=FrozenHistory(max_records=50000,max_record_bytes=16384,max_total_bytes=8*1024**2,name='minimal-cycle-complete')
        runtime=MinimalRuntime(selected,source_clock_epoch='minimal-browser-'+os.urandom(8).hex(),
                               interactive_preview=interactive_preview)
        runtime.network_browser_resume=network_preview
        if a.headset_ipd is not None:
            if not runtime.gripper_control:p.error('headset IPD registration requires the 4310 simulator')
            runtime.operator_headset_ipd=a.headset_ipd
        if recorder is not None and (a.record_qualification or getattr(runtime.configuration,'motion_policy',None) in MINIMAL_MOTION_POLICIES):
            from records import MinimalRecords,qualification_manifest
            records=MinimalRecords(runtime,recorder,a.output/'diagnostics')
            if a.record_qualification:
                manifest=qualification_manifest(runtime,candidate,a.course)
                if a.configuration is not None:
                    import hashlib
                    chosen=a.configuration.resolve();manifest['source_files_sha256'][str(chosen)]=hashlib.sha256(chosen.read_bytes()).hexdigest()
                import hashlib
                fault_driver=HERE/'g1_fault_driver.py'
                manifest['source_files_sha256'][str(fault_driver)]=hashlib.sha256(fault_driver.read_bytes()).hexdigest()
                if retention is not None:
                    for selected in (HERE/'route_endurance.py',a.qualification_retention.resolve()):manifest['source_files_sha256'][str(selected)]=hashlib.sha256(selected.read_bytes()).hexdigest()
                    if retention.get('schema') in ('minimal-g4-retention-v2','minimal-g4-rolling-retention-v1','minimal-g4-diagnostic-retention-v1'):
                        for name in ('g4_campaign.py','g4_torso.py','g4_browser.mjs','g4_ack_evidence.mjs','g4_browser_support.mjs','g4_runner.py','read_g4_campaign.py','rolling_g4.py','rolling_browser.mjs','rhoda_readback.py','moving_endurance.py','cold_endurance.py'):
                            chosen=HERE/name;manifest['source_files_sha256'][str(chosen)]=hashlib.sha256(chosen.read_bytes()).hexdigest()
                    manifest['retention']=retention
                if a.feedback_plan is not None:
                    plan=a.feedback_plan.resolve();raw=plan.read_bytes()
                    if hashlib.sha256(raw).hexdigest()!=a.feedback_plan_sha256:raise ValueError('exact_feedback_plan_sha')
                    manifest['source_files_sha256'][str(plan)]=a.feedback_plan_sha256
                manifest['execution']=dict(owner_cpu=a.owner_cpu,heap='frozen-startup')
                (a.output/'qualification-manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
        def completed_cycle(metrics,token):
            if records is not None:records.cycle(metrics)
            row=dict(**metrics,label=runtime.status_label,channel_reasons={side:runtime.supervisor.channels[side].reason for side in ('left','right')},
                operation_phase=runtime.operations.phase,operation_reason=runtime.operations.reason)
            if recorder is None:rows.append(row)
            complete=pacer.finish(token,metrics)
            if recorder is not None:
                rows.append(dict(row,**{k:v for k,v in complete.items() if k not in row}))
            if profiler is not None:profiler.end_cycle()
            pacer.wait(complete)
        pacer=CyclePacer(runtime.profile)
        from uuid import uuid4
        s=runtime.supervisor
        if not s.connect('operator','minimal-'+uuid4().hex,time.monotonic_ns(),authenticated=True):raise ValueError('fresh_session_refused')
        assets=browser_assets(candidate)
        route=NativeRoute(runtime,a.output/'transport',decoded_rgb=True,browser_clock_epoch=s.source_clock_epoch)
        actions=BrowserActions(runtime,route)
        if not route.transport.ready.wait(10):raise TimeoutError('native_control_startup')
        view=OperatorView(route.transport.claim_decoded_rgb_receiver(),assets,
            dict(model=runtime.model.identity,mount=route.camera_mount,profile=route.render.profile.identity),
            control=dict(bootstrap=actions.bootstrap,endpoint=route.transport.claim_operator_endpoint()),
            **lan_options,
            **(dict(image_detail_directory=route.transport.output/'image-detail'/'operator') if 'operator_image_detail' in runtime.profile.raw else {}))
        if not view.ready.wait(10):raise TimeoutError('operator_view_startup')
        # Recorded and diagnostic execution retain their existing paths.
        if network_preview or (not a.attended and not a.record_qualification and a.configuration is None
                and a.owner_cpu is None and a.owner_profile is None):
            from session_data import SessionData
            from rejoin_recovery import MinimalRejoinRecovery
            from functools import partial
            data=SessionData(runtime,route,actions,view,a.output,assets,
                recovery_factory=partial(MinimalRejoinRecovery,timeout_s=30) if network_preview else MinimalRejoinRecovery,
                disconnect_on_block=True)
        if a.feedback_plan is not None:
            from g1_fault_driver import FeedbackFaultHook
            feedback_hook=FeedbackFaultHook(runtime,a.feedback_plan,a.feedback_plan_sha256)
        if a.record_qualification:
            from teleop_v2 import lifetime
            from g1_fault_driver import owned_inventory
            lifetime._write_once(a.output,'owned-fault-inventory.json',owned_inventory(runtime))
        if a.owner_cpu is not None:
            from qualification_affinity import QualificationAffinity,INHERITED_THREADS_MODE
            if records is not None:records.trace.incidents.prepare_feeders(disarmed=True)
            affinity=QualificationAffinity(INHERITED_THREADS_MODE,owner_cpu=a.owner_cpu)
            affinity.apply(disarmed=not s.operator_enabled and not runtime.plant.support_enabled)
        if getattr(runtime.configuration,'motion_policy',None) in MINIMAL_MOTION_POLICIES:
            from owner_heap import StartupHeap
            heap=StartupHeap('frozen-startup')
            heap.prepare(disarmed=not s.operator_enabled and not runtime.plant.support_enabled)
        print(f'Minimal MuJoCo preview: {url} (starts Disabled)',flush=True)
        a.output.mkdir(parents=True,exist_ok=True)
        (a.output/'ready.json').write_text(json.dumps(dict(original_ns=time.monotonic_ns(),url=url,
            configuration=runtime.configuration.identity,model=runtime.model.identity,
            starts_disabled=not s.operator_enabled,retention_profile=retention_profile))+'\n')
        if a.tracking_diagnostics:
            from math import dist
            tracking_log=(a.output/'tracking.jsonl').open('x',buffering=1)
            from handoff_practice import observe_prop
            import mujoco
            practice_prop = mujoco.mj_name2id(runtime.model.mj, mujoco.mjtObj.mjOBJ_GEOM, 'handoff_baton_contact')
        def health(_):
            if feedback_hook is not None:feedback_hook.poll()
            now=time.monotonic_ns()
            # Capture uses an advancing original physics observation and the
            # unchanged media deadline, including inside a longer owner row.
            # Render/encode remain separate nonblocking owned processes.
            if data is not None:
                data.poll_preview_health(now)
            else:
                packets,_=route.poll(now,actions_only=now<getattr(route,'next_capture_ns',float('inf')))
                actions.pump(packets)
                if view.process.exitcode is not None or view.encoder.process.exitcode is not None:
                    runtime.external_fault('operator_view_exited',time.monotonic_ns())
        diagnostic_failures=[];next_diagnostic_check=0;critical=[];critical_dropped=0;last_critical=None
        gc_audit=GCAudit()
        loop_started_ns=time.monotonic_ns()
        deadline=time.monotonic()+a.seconds
        if a.owner_profile is not None:
            if a.owner_profile.resolve().parent!=a.output.resolve() or a.owner_profile.exists():raise ValueError('new_owned_diagnostic_profile_leaf_required')
            profiler=ActiveOwnerProfile(a.owner_profile)
            result['diagnostic_profile_scope']='Up to10 work cycles after both grabbed arms actually move; acquisition unprofiled; no timing admission.'
        result.update(loop_started_ns=loop_started_ns,requested_seconds=a.seconds,starts_disabled=not s.operator_enabled,
            attended=a.attended,retention_profile=retention_profile)
        while not stop and time.monotonic()<deadline:
            if profiler is not None:profiler.begin_cycle(runtime)
            token=pacer.begin();start=token[0]
            if recorder is not None and start>=next_diagnostic_check:
                next_diagnostic_check=start+1_000_000_000
                if not diagnostic_failures and (not recorder.healthy(start) or not journals.healthy()):
                    diagnostic_failures.append(dict(observed_ns=start,reason='optional_recording_unhealthy'))
                    print('Optional recording incomplete; control freshness and Stop remain active.',flush=True)
                if rolling_root:
                    from records import observer_snapshot
                    snapshot=observer_snapshot(actions,view,records,recorder)
                    if not records.trace.record(snapshot):records.event_drops+=1
            if data is None:
                packets,_=route.poll(start);actions.pump(packets)
            else:
                data.poll(start)
            metrics=runtime.step(sink=None if records is None else records.substep,health_ingress=health)
            if data is None:actions.feedback()
            else:data.feedback()
            cycles+=1
            if tracking_log is not None and cycles%3==0:
                arms={}
                for side,channel in s.channels.items():
                    intent=channel.latest
                    arms[side]=dict(mode=runtime.body.mode(side),reason=channel.reason,
                        error_m=None if intent is None else dist(intent.goal.position,runtime.last_observation.wrist_in_base(side)[0]),
                        ik=runtime.last_ik.get(side))
                positions = runtime.last_observation.qpos
                body = positions[runtime.plant.body_qids]
                jaws = positions[runtime.plant.gripper_qids].reshape(-1, 2).sum(axis=1)
                measured = dict(root_qpos=positions[:7].tolist(), neck_rad=body[14:16].tolist(),
                                lift_m=float(body[16]), jaw_opening_m=jaws.tolist())
                if practice_prop >= 0:
                    measured['practice_prop'] = observe_prop(runtime.plant, practice_prop)
                if runtime.directional_collision:
                    measured['self_collision_blocks'] = runtime.native.driver.directional_blocks()
                    measured['lift_speed_m_s'] = float(runtime.last_observation.qvel[runtime.plant.body_dofs[16]])
                tracking_log.write(json.dumps(dict(cycle=cycles,now_ns=time.monotonic_ns(),label=runtime.status_label,
                    arms=arms,measured=measured,work_ns=metrics['work_ns'],gap_ns=metrics['owner_start_gap_ns'],
                    faults=runtime.faults[-1:]))+'\n')
            edge=(runtime.status_label,tuple(s.channels[side].reason for side in ('left','right')),runtime.operations.phase)
            if edge!=last_critical:
                if len(critical)<256:critical.append(dict(original_ns=start,label=edge[0],channel_reasons=edge[1],phase=edge[2]))
                else:critical_dropped+=1
                last_critical=edge
            completed_cycle(metrics,token)
            if runtime.restart_requested:
                result['termination_reason']='operator_fault_restart'
                break
        result.setdefault('termination_reason','signal_'+str(stop_signal) if stop else 'session_deadline')
        result['loop_finished_ns']=time.monotonic_ns()
        result.update(optional_diagnostic_failures=diagnostic_failures,critical_transitions=critical,critical_transitions_dropped=critical_dropped)
        result.update(faults=list(runtime.faults),stats=runtime.stats,cycles=cycles,configuration=runtime.configuration.identity)
    except BaseException as error:
        result['termination_reason']='error'
        result['error']=repr(error)
        raise
    finally:
        primary_exception=sys.exception();cleanup_interrupt=None
        if tracking_log is not None:tracking_log.close()
        errors=[]
        def cleanup_error(label,error):
            nonlocal cleanup_interrupt
            errors.append(label+':'+repr(error))
            if not isinstance(error,Exception) and cleanup_interrupt is None:cleanup_interrupt=error
        if 'error' in result:
            result['uninitialized_components']=[label for label,component in (
                ('runtime',runtime),('journals',journals),('recorder',recorder),
                ('records',records),('pacer',pacer),('route',route),('actions',actions),('view',view)) if component is None]
        if runtime is not None:
            try:
                from records import plain
                result.update(stats=dict(runtime.stats),cycles=cycles,configuration=runtime.configuration.identity,
                    faults=list(runtime.faults))
                result['final_owner_state']=plain(dict(label=runtime.status_label,
                    operation_phase=runtime.operations.phase,collision_hold=runtime.collision_hold,
                    collision_coverage=runtime.collision_coverage,collision_sample=runtime.collision_sample,
                    last_revision=runtime.last_observation.revision,last_sample_ns=runtime.last_observation.sample_ns,
                    runtime_events_tail=list(runtime.events)[-8:]))
            except BaseException as error:cleanup_error('final_owner_state',error)
            try:
                result['shutdown_started_ns']=time.monotonic_ns()
                s=runtime.supervisor
                if data is None or s.connected:
                    result['shutdown_fence']='supervisor_stop'
                    if not s.stop('preview-close',s.owner,s.session_epoch,time.monotonic_ns()):raise RuntimeError('shutdown_stop_refused')
                else:
                    result['shutdown_fence']='session_disconnected'
                end=time.monotonic()+2.5
                shutdown_cycles=[]
                while time.monotonic()<end and not runtime.at_rest(time.monotonic_ns()):
                    token=pacer.begin();metrics=runtime.step(sink=None if records is None else records.substep)
                    shutdown_cycles.append(metrics)
                    completed_cycle(metrics,token)
                result['shutdown_cycles']=shutdown_cycles
                result['rest_at_close']=runtime.at_rest(time.monotonic_ns())
            except BaseException as error:cleanup_error('braking',error)
        if feedback_hook is not None:
            try:
                feedback_hook.close()
                result['feedback_fault']=dict(started=feedback_hook.started,error=feedback_hook.error,watcher_alive=feedback_hook.watcher.is_alive(),plan_sha256=feedback_hook.plan_sha256)
            except BaseException as error:cleanup_error('feedback_fault',error)
        if profiler is not None:
            try:result['diagnostic_profile']=profiler.close()
            except BaseException as error:cleanup_error('diagnostic_profile',error)
        if affinity is not None:
            try:result['placement']=affinity.close()
            except BaseException as error:cleanup_error('placement',error)
        if gc_audit is not None:
            try:result['gc']=gc_audit.close()
            except BaseException as error:cleanup_error('gc',error)
        if heap is not None:
            try:result['heap']=heap.close()
            except BaseException as error:cleanup_error('heap',error)
        if pacer is not None:
            try:result['final_pacing_tail']=pacer.previous_wait
            except BaseException as error:cleanup_error('pacer',error)
        # Each owned component gets cleanup even if another close fails.
        if data is not None:
            try:
                if data.actions is not None:actions=data.actions
                result['data_session']=data.close()
                errors.extend(rejoin_cleanup_errors(result['data_session']))
                for label in ('view','route'):
                    if label in result['data_session']:result[label]=result['data_session'][label]
            except BaseException as error:cleanup_error('data_session',error)
        for label,component in (('view',view if data is None else None),('route',route if data is None else None),('workers',runtime)):
            if component is not None:
                try:result[label]=component.close()
                except BaseException as error:
                    cleanup_error(label,error)
                    if label=='workers' and isinstance(getattr(component,'cleanup',None),dict):
                        result[label]=component.cleanup
                        # The first cleanup exception remains primary in the
                        # owner, but later interruptions must not disappear.
                        for _,secondary in getattr(component,'_cleanup_exceptions',()):
                            if not isinstance(secondary,Exception) and cleanup_interrupt is None:
                                cleanup_interrupt=secondary
        # A returned receipt can describe a close still in progress or an
        # interrupted close even when no individual failure was recorded.
        workers_receipt=result.get('workers',{})
        if 'cleanup_status' in workers_receipt:
            errors.append('workers:cleanup_status:'+str(workers_receipt['cleanup_status']))
        for failure in workers_receipt.get('cleanup_failures',()):
            errors.append('workers:'+failure['component']+':'+failure['error'])
        if runtime is not None:result['arm_recovery']=getattr(runtime,'recovery_cleanup',None)
        if records is not None:
            try:result['minimal_records']=records.close()
            except BaseException as error:cleanup_error('minimal_records',error)
        if recorder is not None:
            try:result['recorder']=recorder.close()
            except BaseException as error:cleanup_error('recorder',error)
        if journals is not None:
            try:result['journals']=journal_retention.finish()
            except BaseException as error:cleanup_error('journals',error)
        if a.attended or a.record_qualification:
            result['diagnostic_budget']={'owner_stream_bytes':64*1024**2,'owner_journal_bytes':64*1024**2,'browser_bytes':32*1024**2,'metadata_allowance_bytes':16*1024**2,'combined_bytes':176*1024**2,'disk_reserve_bytes':8*1024**3}
            if a.attended_diagnostic_retention_budget is not None:
                from route_endurance import attended_diagnostic_storage_bytes
                result['diagnostic_budget']=dict(owner_stream_bytes=retention['originals_quota_bytes'],
                    owner_journal_bytes=retention['journals_quota_bytes'],
                    browser_bytes=retention['browser_retained_allowance_bytes'],
                    metadata_allowance_bytes=retention['metadata_allowance_bytes'],
                    combined_bytes=attended_diagnostic_storage_bytes(retention),
                    disk_reserve_bytes=retention['reserve_bytes'],preflight_safety_bytes=retention['safety_bytes'],
                    retention_profile=retention_profile)
            elif retention is not None:
                from route_endurance import moving_storage_bytes,g4_storage_bytes
                declared=g4_storage_bytes(retention)if retention.get('schema') in ('minimal-g4-retention-v2','minimal-g4-rolling-retention-v1','minimal-g4-diagnostic-retention-v1')else moving_storage_bytes(retention)
                result['diagnostic_budget']=dict(owner_stream_bytes=retention['originals_quota_bytes'],owner_journal_bytes=retention['journals_quota_bytes'],browser_bytes=retention['browser_retained_allowance_bytes'],metadata_allowance_bytes=retention['metadata_allowance_bytes'],combined_bytes=declared,retention_schema=retention['schema'],disk_reserve_bytes=retention['reserve_bytes'],retention_sha256=a.qualification_retention_sha256)
            result['cycle_history']=rows.receipt() if hasattr(rows,'receipt') else None
            result['action_history']=actions.rows.receipt() if actions is not None else None
            if rolling_root:
                result['rolling_observer_terminal']=dict(original_ns=time.monotonic_ns(),
                    owner_history_drops=None if actions is None else actions.rows.dropped,
                    owner_feedback_trace_failures=None if actions is None else actions.counts.get('feedback_trace_failures',0),
                    owner_event_drops=None if records is None else records.event_drops,
                    owner_record_drops=result.get('recorder',{}).get('dropped'),
                    gateway_feedback_trace_failures=None if 'view' not in result else result['view']['control']['counts'].get('feedback_trace_failures',0))
                missing=[name for name,value in result['rolling_observer_terminal'].items() if value is None]
                if missing:result['rolling_observer_terminal']['missing_fields']=missing
            result['debug_window']='cycles.json/actions.json contain rolling windows; complete originals are in original streams and journal-archive'
            result['evidence_incomplete']=bool('error' in result or result.get('optional_diagnostic_failures') or
                result.get('cycle_history') and result['cycle_history'].get('drops') or
                rolling_root and result['rolling_observer_terminal'].get('missing_fields') or
                records is not None and not result.get('minimal_records',{}).get('complete') or
                recorder is not None and not result.get('recorder',{}).get('drained') or
                journals is not None and result.get('journals',{}).get('error'))
        result['cleanup_errors']=errors
        a.output.mkdir(parents=True,exist_ok=True)
        (a.output/'cycles.json').write_text(json.dumps(list(rows))+'\n')
        (a.output/'preview-result.json').write_text(json.dumps(result,indent=2,default=str)+'\n')
        if actions is not None:(a.output/'actions.json').write_text(json.dumps(list(actions.rows),default=str)+'\n')
        if cleanup_interrupt is not None and primary_exception is None:raise cleanup_interrupt
    if result['termination_reason'] == 'operator_fault_restart' and not result['cleanup_errors'] and not stop:
        return RESTART_PREVIEW
    return int('error'in result or bool(result.get('cleanup_errors')) or result.get('rest_at_close')is False)


if __name__=='__main__':raise SystemExit(main())
