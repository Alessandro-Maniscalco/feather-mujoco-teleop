"""Bounded originals and advisory incident queue; no control or rearm authority."""
from dataclasses import asdict,is_dataclass
from pathlib import Path
import time
import hashlib,importlib.util,json
import numpy as np
from teleop_v2.body_physics_record import SCHEMA,WAN_SCHEMA,GROUPS,MODES,PHASES,AUTHORITY,TIMES,FLAGS,OPERATION,dtype_for
from teleop_v2.body_physics_record import GRIPPER_DIMENSIONS,GRIPPER_SCHEMA,GRIPPER_WAN_SCHEMA

MINIMAL_MOTION_POLICIES=frozenset(("rhoda_joint_collision_local_hold_v1","rhoda_joint_collision_live_swerve_v1"))

def qualification_manifest(runtime,candidate,course):
    """Pin inspected inputs before motion; offline readers rehash every leaf."""
    from teleop_v2.evidence import source_manifest
    candidate=Path(candidate).resolve();base=Path(__file__).resolve().parents[1]
    manifest=source_manifest(candidate)
    # source_manifest already hashes candidate source and native artifacts.
    hashes={str(candidate/p):sha for key in ('files','runtime_artifacts') for p,sha in manifest[key].items()}
    paths=set()
    # Pin this workflow's executing/reading code, not unrelated cold/route
    # helpers, tests, or mutable attended-session directories.
    paths.update(base/'minimal'/name for name in ('runtime.py','collision.py','records.py','pacing.py','preview.py',
        'attended.py','configuration.json','qualification_course.py','qualification_browser.mjs','park_readiness.mjs','qualify_record.py',
        'arm_worker_recovery.py'))
    paths.add(base/'neck-follow/candidate/operator/camera/control-wire.mjs')
    # The consolidated contract and historical digest catalog are release inputs.
    # Archived decision contents remain private and are not claimed as reproduced.
    paths.update((base/'minimal/rhoda_guard.py',base/'REQUIREMENTS_and_SPECS.md',
        base/'docs/DECISIONS_INDEX.md',base/'qualification-decisions.json',base/'operator-app/recording.py'))
    # Recheck the inputs used to construct the owner; a valid earlier load is not
    # evidence that their bytes are still present and unchanged at recording time.
    asset_files=runtime.model.manifest['files']
    if len(runtime.configuration.files)!=3 or not isinstance(asset_files,dict) or not asset_files:
        raise ValueError('qualification_inputs_missing')
    expected_inputs=(*runtime.configuration.files,*asset_files.items())
    paths.update(Path(p) for p in getattr(runtime,'execution_artifacts',()))
    monitor=base/'minimal/collision_monitor.py'
    if monitor.is_file(): paths.add(monitor)
    digest=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
    for path in sorted(paths):
        if str(path) not in hashes:hashes[str(path)]=digest(path)
    for path,expected in getattr(runtime,'execution_artifact_sha256',{}).items():
        if digest(path)!=expected or hashes.get(path)!=expected:
            raise ValueError('loaded_native_artifact_changed_since_startup: '+path)
    for path,expected in expected_inputs:
        path=str(Path(path));actual=digest(path)
        if actual!=expected or (path in hashes and hashes[path]!=actual):
            raise ValueError('qualification_input_changed: '+path)
        hashes[path]=actual
    latency=getattr(getattr(runtime,'latency_profile',None),'name','local-v1')
    return dict(**({'latency_profile':latency} if latency!='local-v1' else {}),schema='minimal-qualification-inputs-v2',contract_binding='consolidated-source-release; archived-decision-contents-not-included',configuration_identity=runtime.configuration.identity,
        model_identity=runtime.model.identity,course_sha256=digest(course),candidate=manifest,
        source_files_sha256=hashes,
        control_authority='None: evidence manifest only; original local input and feedback gates remain binding.')


def plain(value):
    if isinstance(value,np.ndarray):return value.tolist()
    if isinstance(value,np.generic):return value.item()
    if is_dataclass(value):return plain(asdict(value))
    if isinstance(value,dict):return {k:plain(v) for k,v in value.items()}
    if isinstance(value,(tuple,list)):return [plain(v) for v in value]
    return value


class StreamMinimalPhysics:
    """Copy the applied pre-interval authority and acquired post-interval sample."""
    def __init__(self,runtime,recorder):
        if runtime.configuration.motion_policy not in MINIMAL_MOTION_POLICIES:
            raise ValueError('explicit_minimal_record_owner_required')
        self.runtime,self.recorder=runtime,recorder;m=runtime.model.mj
        self.dtype=dtype_for(m.nq,m.nv,m.nu);self.row=np.zeros(1,dtype=self.dtype);self.sample=self.row[0]
        self.boundary=np.zeros(5,dtype='<i8');self.count=self.drops=self.guard_rejected=0;self.first_error=None
        profile=getattr(getattr(runtime,'latency_profile',None),'name','local-v1')
        from teleop_v2.latency_profile import latency_profile
        timing=latency_profile(profile)
        schema=(GRIPPER_SCHEMA,GRIPPER_WAN_SCHEMA) if (m.nq,m.nv,m.nu)==GRIPPER_DIMENSIONS else (SCHEMA,WAN_SCHEMA)
        metadata=dict(**({'latency_profile':profile,'input_lifetime_ns':timing.input_ns} if profile!='local-v1' else {}),encoding=schema[profile!='local-v1'],nq=m.nq,nv=m.nv,nu=m.nu,record_bytes=self.dtype.itemsize,
            physics_period_ns=2_000_000,times=TIMES,flags=FLAGS,authority=AUTHORITY,operation=OPERATION,
            modes=MODES,phases=PHASES,groups=GROUPS,model=runtime.model.identity,configuration=runtime.configuration.identity,
            motion_policy=runtime.configuration.motion_policy,authority_timing='Exact pre-applied interval; measured vectors and acquisition time are post-interval originals.',
            passive_reference='Acquired passive measured vectors for guard comparison; support=false and mode=hold grant no pursuit.',
            park_budget='Zero encodes no ordinary source budget for local park pursuit; exact ParkOperation deadline/hash supplies its distinct authority.',
            certificate_link=None)
        self.stream=recorder.stream('complete-body-physics-substeps',metadata)
        self.boundaries=recorder.stream('minimal-interval-boundaries',dict(encoding='minimal-interval-boundaries-v1',
            fields=('prior_revision','prior_sample_ns','fence_ns','acquired_revision','acquired_sample_ns'),record_bytes=40))

    @staticmethod
    def text(value,limit):
        if type(value)is not str:raise ValueError('owned_text_required')
        raw=value.encode('utf8')
        if len(raw)>limit or b'\0'in raw:raise ValueError('bounded_owned_text_required')
        return raw

    def record(self,o,verdict,body,wheels):
        self.count+=1;self.guard_rejected+=not verdict.accepted
        try:
            rt=self.runtime;b=rt.last_applied_interval;raw=o.original;r=self.sample
            if b is None or b['prior_revision']+1!=raw.revision or b['prior_sample_ns']>=raw.sample_ns:
                raise ValueError('exact_pre_interval_binding_required')
            r['times']=(raw.sample_ns,round(raw.simulation_time_s*1e9),raw.revision,(rt.stats['substeps']-1)//20)
            r['simulation_time_s']=raw.simulation_time_s
            r['flags']=(o.support_enabled,b['support_enabled'],b['operator_enabled'],b['stop_latched'],
                b['healthy'],b['focused'],b['clock_valid'],b['connected'])
            r['session']=self.text(b['session_epoch'],256);r['context']=b['generations'];r['last_commit']=b''
            op=b['operation'];r['operation'][:2]=(b['operation_generation'],PHASES.index(b['operation_phase']))
            r['operation'][2:]=-1;r['operation_hash']=b''
            if op is not None:
                req=op.request;r['operation'][2:]=(op.admitted_ns,op.deadline_ns,req.recognized_ns,
                    req.edge_generation,req.edge_original_ns,req.source_original_ns)
                r['operation_hash']=hashlib.sha256(json.dumps(asdict(op),sort_keys=True,separators=(',',':')).encode()).hexdigest().encode()
            if tuple(x[0] for x in b['axes'])!=GROUPS:raise ValueError('exact_record_axis_order')
            for i,(name,mode,deadline,budget,source,epoch,revision) in enumerate(b['axes']):
                passive=mode=='passive'
                mode='hold' if passive else mode
                local_park=(mode=='pursuit' and source is None and b['parking'] and op is not None and deadline==op.deadline_ns)
                if mode=='pursuit' and budget is None and not local_park:raise ValueError('ordinary_pursuit_budget_required')
                r['authority'][i]=(MODES.index(mode),deadline,-1,-1,-1,-1,
                    (0 if budget is None else budget) if mode=='pursuit' else -1,revision,0)
                r['clock'][i]=b''
                if source is not None:
                    clock=self.text(source.clock_epoch,256);r['clock'][i]=clock
                    r['authority'][i,2:6]=(source.original,source.earliest_ns,source.latest_ns,source.proof_expires_ns)
                    r['authority'][i,8]=len(clock)
            r['body_measured'][:]=(o.body.position,o.body.velocity,o.body.acceleration,o.body_effort)
            r['wheel_measured'][:]=(o.wheels.position,o.wheels.velocity,o.wheels.acceleration,o.wheel_effort)
            br=o.body if b['body_reference'] is None else b['body_reference']
            wr=o.wheels if b['wheel_reference'] is None else b['wheel_reference']
            for i,key in enumerate(('position','velocity','acceleration')):
                r['body_reference'][i]=getattr(br,key);r['wheel_reference'][i]=getattr(wr,key)
            r['actuator_force']=raw.actuator_force;r['qpos']=raw.qpos;r['qvel']=raw.qvel;r['qacc']=raw.qacc
            for i,side in enumerate(('left','right')):
                position,rotation=raw.wrists[side];r['wrists_world'][i,:3]=position;r['wrists_world'][i,3:]=rotation.reshape(-1)
            r['base_world'][:3]=raw.base_position;r['base_world'][3:]=raw.base_rotation.reshape(-1)
            self.boundary[:]=(b['prior_revision'],b['prior_sample_ns'],b['fence_ns'],raw.revision,raw.sample_ns)
            ok=self.recorder.offer(self.stream,self.row.tobytes())
            ok=self.recorder.offer(self.boundaries,self.boundary.tobytes()) and ok
            self.drops+=not ok;return ok
        except Exception as error:
            self.drops+=1
            if self.first_error is None:self.first_error=type(error).__name__+':'+str(error)[:160]
            return False

    def receipt(self):return dict(stream=self.stream,boundary_stream=self.boundaries,count=self.count,drops=self.drops,
        guard_rejected=self.guard_rejected,error=self.first_error,complete=self.drops==0 and self.first_error is None)


class MinimalRecords:
    """Actual-step sink plus bounded runtime events and existing advisory queue."""
    def __init__(self,runtime,recorder,directory,*,trace_factory=None):
        if trace_factory is None:
            source=Path(__file__).resolve().parents[1]/'operator-app/recording.py'
            spec=importlib.util.spec_from_file_location('_minimal_shared_recording',source)
            module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
            trace_factory=module.StreamTrace
        self.runtime,self.recorder=runtime,recorder
        self.physics=StreamMinimalPhysics(runtime,recorder);self.trace=trace_factory(recorder,directory)
        self.last_event=None;self.last_collision=None;self.fault_count=0;self.event_loss=False
        self.event_drops=0;self.closed=False

    def substep(self,*args):return self.physics.record(*args)

    def cycle(self,metrics):
        rt=self.runtime
        try:
            self.trace.record(dict(kind='minimal_owner_boundary',original_ns=metrics['owner_completed_ns'],
                physics_revision=metrics['final_revision'],status=rt.status_label,operation_phase=rt.operations.phase,
                session_epoch=rt.supervisor.session_epoch))
            events=tuple(rt.events);start=0
            if self.last_event is not None:
                found=next((i for i,e in enumerate(events)if e is self.last_event),None)
                if found is None:self.event_loss=True
                else:start=found+1
            for event in events[start:]:
                if not self.trace.record(dict(kind='minimal_runtime_event',event=plain(event))):self.event_drops+=1
            if events:self.last_event=events[-1]
            sample=rt.collision_sample
            if sample is not None and sample['checked_ns']!=self.last_collision:
                if not self.trace.record(dict(kind='minimal_collision_sample',**plain(sample))):self.event_drops+=1
                self.last_collision=sample['checked_ns']
            for fault in rt.faults[self.fault_count:]:
                trigger=dict(kind='minimal_fault',reason=fault['reason'],original_ns=fault['now_ns'],
                    physics_revision=fault.get('physics_revision'),sample_ns=fault.get('sample_ns'),simulation_s=fault.get('simulation_s'),
                    queued_observation_revision=rt.last_observation.revision,queued_observation_sample_ns=rt.last_observation.sample_ns,
                    configuration=rt.configuration.identity,model=rt.model.identity,
                    details=plain(fault.get('details')))
                if not self.trace.fault(fault['reason'],trigger,epoch=rt.supervisor.session_epoch,material_identity=rt.configuration.identity):self.event_drops+=1
                self.fault_count+=1
        except Exception:
            self.event_drops+=1

    def close(self):
        if self.closed:return self.final
        self.closed=True;trace=self.trace.close();physics=self.physics.receipt()
        self.final=dict(physics=physics,trace=trace,event_loss=self.event_loss,event_drops=self.event_drops,
            fault_triggers=self.fault_count,complete=physics['complete'] and not self.event_loss and self.event_drops==0 and
            trace['stream_drops']==0 and trace['incidents']['capture_complete'])
        return self.final


def observer_snapshot(actions,view,records,recorder):
    """Original passive counter observation; unavailable sources stay unknown."""
    observed=time.monotonic_ns()
    journal=None if view.journals is None else view.journals.get('deliveries')
    gateway_bound=(journal is not None and getattr(journal,'rolling',False)
        and not journal.closed and view.ready.is_set() and view.process.exitcode is None)
    return dict(kind='rolling_observer_counters',original_ns=observed,
        owner_history_drops=actions.rows.dropped,
        owner_feedback_trace_failures=actions.counts.get('feedback_trace_failures',0),
        owner_event_drops=records.event_drops,owner_record_drops=recorder.ring.dropped,
        gateway_feedback_trace_failures=journal.ring.load(184) if gateway_bound else None,
        gateway_source_stream=journal.stream if gateway_bound else None)
