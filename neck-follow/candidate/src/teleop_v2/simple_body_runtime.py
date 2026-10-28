"""Explicit guarded-target MuJoCo path. No ordinary whole-body trajectory proofs."""
from dataclasses import dataclass,asdict
from collections import deque
from pathlib import Path
import hashlib,json,time
import numpy as np
from .body_runtime import BodyRuntime
from .body_groups import GROUPS,INDICES
from .target_references import TargetBodyReferences,TargetWheelReferences
from .motion import JointState
from .domain import INPUT_LIFETIME_NS
from .workers import LatestWorker,Job
from .ik_targets import ik_target_factory

def _immutable_joint_snapshot(state):
    # Guard-approved executor states own read-only arrays and are replaced,
    # never mutated. Reuse that immutable q/v/a value for original recording.
    if (type(state)is JointState and all(type(v)is np.ndarray and v.dtype==np.float64 and
            v.flags.owndata and not v.flags.writeable for v in(state.position,state.velocity,state.acceleration))):
        return state
    snapshot=JointState.create(state.position,state.velocity,state.acceleration)
    for values in(snapshot.position,snapshot.velocity,snapshot.acceleration):values.setflags(write=False)
    return snapshot

@dataclass
class PendingIKTarget:
    identity:str
    intent:object
    submitted_ns:int
    deadline_ns:int
    context:tuple
    revoked:bool=False

class SimpleBodyRuntime(BodyRuntime):
    """Factory is the production entry; direct worker-free guard injection is test-only."""
    qualified=False
    # Ordinary handoff/admission work is wall-scheduled. Authority, acquired
    # feedback, expiry and independent control removals still fence every2ms.
    ordinary_ingress_period_ns=8_000_000
    def __init__(self,configuration,*,motion_guard=None,region_guard=None,guard_context=None,
                 guard_artifact_sha256=None,workers=True,**kwargs):
        if configuration.motion_policy!="guarded_targets_v1":raise ValueError("explicit_guarded_target_selection_required")
        if motion_guard is None and workers:raise ValueError("production_guard_launch_pin_required")
        if motion_guard is None and(region_guard is None or guard_context is None or
                type(guard_artifact_sha256)is not str or len(guard_artifact_sha256)!=64):
            raise ValueError("pinned_motion_guard_required_before_startup")
        self.region_service=None;self.region_cache=None;self._region_request_serial=0;self._next_region_request_ns=0;self._next_target_poll_ns=0
        self._head_receipt=None;self._body_receipt=None;self._journalled_brakes=deque(maxlen=128)
        super().__init__(configuration,workers=False,**kwargs)
        if motion_guard is not None:
            if type(motion_guard)is not dict or set(motion_guard)not in({"path","sha256"},{"path","sha256","stopping_kernel"}):raise ValueError("exact_motion_guard_launch_pin_required")
            raw=Path(motion_guard["path"]).read_bytes()
            if hashlib.sha256(raw).hexdigest()!=motion_guard["sha256"]:raise ValueError("motion_guard_launch_digest")
            # Root selects these reviewed modules and artifact; never hash/load in the servo loop.
            from .qualified_region import RegionGuard,RegionCertificate,guard_context as expected_context,digest
            from .region_cache import RegionCache,builder_identity
            from .guard_launch import load_stopping_kernel
            guard_context=expected_context(configuration,self.plant,self.geometry)
            decoded=json.loads(raw)
            certificate=RegionCertificate.from_dict(decoded,guard_context,digest(decoded))
            self.region_cache=RegionCache(certificate,expected_builder_identity=builder_identity(guard_context),max_cells=64)
            kernel=load_stopping_kernel(motion_guard.get("stopping_kernel"))
            region_guard=RegionGuard(certificate,self.body_profile,self.dynamics.wheels,expected_context=guard_context,
                region_cache=self.region_cache,numeric_guard=self.guard._numeric,stopping_kernel=kernel,
                expected_stopping_kernel_identity=None if kernel is None else motion_guard["stopping_kernel"]["identity"])
            if kernel is not None:
                executed={str(Path(p).resolve())for p in region_guard.runtime_artifact_paths()}
                if executed!=set(motion_guard["stopping_kernel"]["artifacts"]):raise ValueError("complete_executed_guard_artifacts_not_pinned")
            guard_artifact_sha256=motion_guard["sha256"]
        if (region_guard.certificate.context!=guard_context or guard_context.configuration!=configuration.identity or
                guard_context.model!=self.model.identity or guard_context.limits!=self.body_profile.identity or
                guard_context.geometry!=self.geometry.proof_identity):
            raise ValueError("motion_guard_configuration_model_limits_binding")
        self.motion_guard=region_guard;self.guard_context=guard_context;self.guard_artifact_sha256=guard_artifact_sha256
        self._region_epoch=(self.supervisor.config_hash,self.supervisor.model_hash,self.supervisor.scene_revision)
        self._install_target_references()
        self.ik_pending={n:None for n in("left","right")};self._ik_serial=0;self._region_holds={};self._target_frames={n:None for n in GROUPS}
        self.stats.update(ik_targets=0,guard_checks=0,guard_refusals=0,brake_fallbacks=0,maximum_ik_pending=0)
        initial=self._assess_current(self.last_observation.sample_ns)
        if not initial.accepted or not initial.brake_valid:raise ValueError("initial_state_outside_qualified_motion_region:"+initial.reason)
        try:
            if workers:
                from .worker_archive import DISK_POLICY
                archive=kwargs.get("worker_archive_dir")
                for side in("left","right"):
                    self.workers[side]=LatestWorker(ik_target_factory,configuration,side,name="teleop-v2-ik-target-"+side,
                        archive_dir=None if archive is None else Path(archive)/side,
                        archive_options=dict(storage_policy=DISK_POLICY,max_jobs=(1<<63)-1,max_bytes=512*1024**2,min_free_bytes=8*1024**3))
            if self.region_cache is not None and workers:
                from .region_service import RegionService,region_builder_factory
                from .region_cache import RegionBuildResult
                region_worker=LatestWorker(region_builder_factory,configuration,asdict(guard_context),tuple(region_guard.origin_qpos),
                    name="teleop-v2-region-builder",
                    archive_dir=None if kwargs.get("worker_archive_dir")is None else Path(kwargs["worker_archive_dir"])/"region",
                    archive_options=dict(storage_policy=DISK_POLICY,max_jobs=(1<<63)-1,max_bytes=512*1024**2,min_free_bytes=8*1024**3))
                self.workers["region"]=region_worker
                self.region_service=RegionService(self.region_cache,region_worker,RegionBuildResult.from_dict,record=self._record,context=guard_context)
        except BaseException:
            self.close();raise
        self._record(dict(kind="guarded_motion_startup",configuration=configuration.identity,model=self.model.identity,
            policy=configuration.motion_policy,region_identity=region_guard.identity,region_artifact_sha256=guard_artifact_sha256,
            region_context=guard_context,initial_observation=self.last_observation,initial_body=self.body.state,initial_wheels=self.wheels.state,executing_generators="one_per_axis",ik_workers=tuple(n for n in self.workers if n!="region"),ordinary_path_certificates=False,
            region_worker="region"in self.workers,region_cache_capacity=64 if self.region_cache is not None else None,
            geometry_request_period_ns=20_000_000,geometry_lookahead_s=.08,geometry_proof_slice_ms=8,geometry_worker_attempt_ns=40_000_000,
            stopping_kernel_identity=None if motion_guard is None or "stopping_kernel"not in motion_guard else motion_guard["stopping_kernel"]["identity"],
            pinned_guard_artifacts=None if motion_guard is None else motion_guard.get("stopping_kernel")))
    def dispatcher(self,select):
        dispatcher=super().dispatcher(select)
        handler=dispatcher.head_handler
        def accepted_head(action,source,frame,now_ns):
            accepted=handler(action,source,frame,now_ns)
            if accepted:self._head_receipt=(source,action.stamp,action.sequence,action.action_id)
            return accepted
        dispatcher.head_handler=accepted_head
        return dispatcher
    def accept_body(self,action,source,frame,now_ns,ready,continuity):
        accepted=super().accept_body(action,source,frame,now_ns,ready,continuity)
        if accepted:self._body_receipt=(source,action.stamp,action.sequence,action.action_id)
        return accepted
    def _install_target_references(self):
        self.body=TargetBodyReferences(self.body.state,self.body_profile)
        self.wheels=TargetWheelReferences(self.wheels.state,self.dynamics.wheels)
    def _refresh_disabled_hold(self,now_ns):
        changed=super()._refresh_disabled_hold(now_ns)
        if changed and hasattr(self,"motion_guard"):self._install_target_references()
        return changed
    def request_operation(self,request,now_ns):
        if request.kind=="enable":
            decision=self._assess_current(now_ns)
            if not decision.accepted or not decision.brake_valid:return False
        accepted=super().request_operation(request,now_ns)
        if accepted and request.kind=="enable":
            self._install_target_references()
            decision=self._assess_current(now_ns)
            if not decision.accepted or not decision.brake_valid:
                self.external_fault("enabled_hold_outside_motion_region",now_ns,dict(reason=decision.reason))
                return False
        return accepted
    def _ik_context(self,side):
        s=self.supervisor
        edges=self._continuity()
        return(s.owner,self._body_context(),(edges[0],edges[1 if side=="left"else 2]),s.stamp(side))
    def _retire(self,reason):
        if hasattr(self,"ik_pending"):
            for p in self.ik_pending.values():
                if p is not None:p.revoked=True
        super()._retire(reason)
    def _current_guard_args(self,now_ns):
        o=self.last_observation
        actual=(self.supervisor.config_hash,self.supervisor.model_hash,self.supervisor.scene_revision)
        if actual!=self._region_epoch:
            if self.region_service is not None:self.region_service.invalidate("selected_context_changed",now_ns)
            self.external_fault("motion_region_context_changed",now_ns)
            raise RuntimeError("motion_region_context_changed_fallback_unproved")
        return dict(wheel_reference=self.wheels.state,
            measured_wheels=JointState.create(o.qpos[self.plant.wheel_qids],o.qvel[self.plant.wheel_dofs],o.qacc[self.plant.wheel_dofs]),
            origin_qpos=o.qpos,now_ns=now_ns,measurement_ns=o.sample_ns,context=self.guard_context)
    def _executing_brakes(self):
        if self.region_cache is None:return{}
        brakes=self.body.executing_brakes(self.guard_context)|self.wheels.executing_brakes(self.guard_context)
        for group,(binding,elapsed)in brakes.items():
            if binding.program_identity not in self._journalled_brakes:
                self._journalled_brakes.append(binding.program_identity)
                self._record(dict(kind="guarded_brake_program",group=group,program_identity=binding.program_identity,
                    program=binding.to_dict(),region_identity=self.motion_guard.identity,
                    physics_revision=self.plant.revision,measurement_ns=self.last_observation.sample_ns))
        return brakes
    def _assess_current(self,now_ns):
        o=self.last_observation
        self.stats["guard_checks"]+=1
        return self.motion_guard.assess_current(self.body.state,
            JointState.create(o.qpos[self.plant.body_qids],o.qvel[self.plant.body_dofs],o.qacc[self.plant.body_dofs]),
            executing_brakes=self._executing_brakes(),**self._current_guard_args(now_ns))
    def _assess(self,next_body,next_wheels,now_ns,*,mode=None,braking_groups=()):
        o=self.last_observation
        ordinary=tuple(n for n in GROUPS if self.body.mode(n)=="pursuit"and n not in braking_groups)
        if self.wheels.reference.mode=="pursuit"and"wheels"not in braking_groups:ordinary+=("wheels",)
        if mode is None:mode="ordinary"if ordinary else"brake"
        self.stats["guard_checks"]+=1
        return self.motion_guard.assess(self.body.state,
            JointState.create(o.qpos[self.plant.body_qids],o.qvel[self.plant.body_dofs],o.qacc[self.plant.body_dofs]),next_body,
            next_wheels=next_wheels,authority_valid=True,mode=mode,ordinary_groups=ordinary,
            executing_brakes=self._executing_brakes(),**self._current_guard_args(now_ns))
    def _reject_ik(self,side,pending,now_ns,reason,**details):
        self.stats["rejections"]+=1
        self._record(dict(kind="ik_target_rejected",identity=pending.identity,side=side,now_ns=now_ns,
            reason=reason,worker_deadline_ns=pending.deadline_ns,revoked=pending.revoked,**details))
    def _poll_ik(self,now_ns):
        clock=getattr(self,"_admission_clock",None)
        for side in("left","right"):
            if clock is not None:now_ns=clock()
            worker=self.workers.get(side)
            if worker is None:continue
            pending=self.ik_pending[side]
            if pending is not None and(now_ns>=pending.deadline_ns or worker.process.exitcode is not None):
                self.ik_pending[side]=None
                self._reject_ik(side,pending,now_ns,"worker_deadline"if worker.process.exitcode is None else"worker_exited")
                pending=None
            try:deferred=worker.poll_deferred()
            except Exception as error:
                if pending is not None:
                    self.ik_pending[side]=None;self._reject_ik(side,pending,now_ns,"malformed_worker_envelope",error=type(error).__name__)
                continue
            if deferred is None:continue
            if pending is None or deferred.identity!=pending.identity:
                self._record(dict(kind="ik_unmatched_result",side=side,identity=deferred.identity));continue
            self.ik_pending[side]=None
            try:
                result=deferred.materialize()
                if clock is not None:now_ns=clock()
                valid=bool(not pending.revoked and pending.context==self._ik_context(side)and
                    result.identity==pending.identity and result.error is None and result.deadline_ns==pending.deadline_ns and
                    pending.submitted_ns<=result.started_ns<=result.finished_ns<result.deadline_ns and now_ns<result.deadline_ns and
                    type(result.payload)is dict and result.payload.get("accepted")is True and
                    result.payload.get("configuration")==self.configuration.identity and result.payload.get("model")==self.model.identity)
                target=np.asarray(result.payload.get("target"),dtype=float)if valid else None
                ix=INDICES[side]
                valid=bool(valid and target.shape==(7,)and np.isfinite(target).all()and
                    np.all(target>=self.body_profile.lower[ix])and np.all(target<=self.body_profile.upper[ix]))
            except Exception as error:
                self._reject_ik(side,pending,now_ns,"malformed_worker_result",error=type(error).__name__);continue
            if valid:
                decision=self._assess_current(now_ns)
                if clock is not None:
                    now_ns=clock();self._enforce(now_ns)
                valid=bool(not pending.revoked and pending.context==self._ik_context(side) and
                    now_ns<pending.deadline_ns) and self.supervisor.admit_guarded_target(pending.intent,now_ns,submitted_ns=pending.submitted_ns,
                    worker_deadline_ns=pending.deadline_ns,identity=pending.identity,
                    region_identity=self.motion_guard.identity,local_guard_validated=decision.accepted and decision.brake_valid)
            if valid:
                deadline=pending.intent.source.earliest_ns+INPUT_LIFETIME_NS
                self.body.replace(side,target,deadline,now_ns);self.committed_sources[side]=pending.intent.source;self._target_frames[side]=pending.intent.presented_frame
                self.last_commit_identity=pending.identity;self.stats["commits"]+=1;self.stats["arm_commits"][side]+=1;self.stats["ik_targets"]+=1
                newest=self.supervisor.channels[side].latest
                lag=newest.source.original-pending.intent.source.original
                self._record(dict(kind="body_target_commit",identity=pending.identity,channel=side,now_ns=now_ns,
                    source=pending.intent.source,source_deadline_ns=deadline,target=tuple(target),target_kind="joint_position",target_units="rad",intent_sequence=pending.intent.sequence,
                    stamp=pending.intent.stamp,presented_frame=pending.intent.presented_frame,submitted_ns=pending.submitted_ns,
                    worker_finished_ns=result.finished_ns,source_lag_ns=lag,
                    region_identity=self.motion_guard.identity,cell_id=decision.cell_id,worker_deadline_ns=pending.deadline_ns))
            else:self._reject_ik(side,pending,now_ns,"obsolete_or_invalid_result",error=result.error,worker_finished_ns=result.finished_ns)
    def _schedule_ik(self,now_ns):
        clock=getattr(self,"_admission_clock",None)
        if clock is not None:now_ns=clock()
        for side in("left","right"):
            if self.ik_pending[side]is not None:continue
            c=self.supervisor.channels[side];intent=c.latest;worker=self.workers.get(side)
            if(intent is None or self.supervisor._intent_reason(intent,now_ns)or
                    self.last_submitted[side]==(intent.stamp,intent.sequence)or worker is None or
                    not worker.ready.is_set()or worker.process.exitcode is not None):continue
            self._ik_serial+=1;identity="ik-"+side+":"+str(self._ik_serial);deadline=min(now_ns+40_000_000,intent.source.earliest_ns+INPUT_LIFETIME_NS)
            if deadline<=now_ns:continue
            q=self.last_observation.qpos.copy();q[self.plant.body_qids]=self.body.state.position
            payload=dict(configuration=self.configuration.identity,intent=intent,qpos=q,submitted_ns=now_ns,deadline_ns=deadline)
            if not worker.submit(Job(identity,deadline,payload)):self.stats["offer_refusals"]+=1;continue
            self.ik_pending[side]=PendingIKTarget(identity,intent,now_ns,deadline,self._ik_context(side))
            self.last_submitted[side]=(intent.stamp,intent.sequence);self.stats["jobs"]+=1
            self.stats["maximum_ik_pending"]=max(self.stats["maximum_ik_pending"],sum(p is not None for p in self.ik_pending.values()))
            self._record(dict(kind="ik_target_submitted",identity=identity,side=side,submitted_ns=now_ns,worker_deadline_ns=deadline,source=intent.source))
    def _replace_auxiliary(self,now_ns):
        clock=getattr(self,"_admission_clock",None)
        if clock is not None:now_ns=clock()
        if self.operations.parking:
            self.wheels.brake()
            o=self.last_observation
            arms_done=all(self.body.stationary_at(n,self.plant.park_position[INDICES[n]])for n in("left","right"))and np.all(abs(o.arm_position-self.plant.park_position[:14])<=self.body_profile.tracking_error[:14])and np.all(abs(o.arm_velocity)<=self.profile.raw["stationary_velocity_rad_s"])and np.all(abs(o.arm_acceleration)<=self.profile.raw["stationary_acceleration_rad_s2"])
            names=("head","torso")if self._park_stage=="head_torso"or arms_done else("left","right")
            stage="head_torso"if names[0]=="head"else"arms"
            transition=stage!=self._park_stage
            if transition or any(self.body.mode(n)=="hold"and not self.body.stationary_at(n,self.plant.park_position[INDICES[n]])for n in names):
                if clock is not None:
                    now_ns=clock();self._enforce(now_ns)
                    if not self.operations.parking:return
                self._park_stage=stage
                for n in names:self.body.replace(n,self.plant.park_position[INDICES[n]],self.operations.operation.deadline_ns,now_ns);self.committed_sources[n]=None
                self._record(dict(kind="guarded_park_stage"if transition else"guarded_park_target_refreshed",stage=stage,now_ns=now_ns,
                    refresh_witness=None if transition else{n:self._region_holds.get(n)for n in names},operation=self.operations.operation,
                    region_identity=self.motion_guard.identity,original_observation=self.last_observation,
                    original_reference=self.body.state,original_wheels=self.wheels.state,physics_revision=self.plant.revision,
                    operation_generation=self.operations.generation,target_groups=names,
                    targets={n:tuple(self.plant.park_position[INDICES[n]])for n in names},
                    snapshot_capture_phase="before_local_park_reference_adoption",
                    park_event_id="park:"+str(self.operations.generation)+":"+str(self.plant.revision)+":"+stage))
            return
        if not self.supervisor.connected:return
        h=self.head.latest
        if h is not None and self.last_submitted["head"]!=h.source.original:
            if clock is not None:
                now_ns=clock();self._enforce(now_ns);h=self.head.latest
            if self.head.available(h,now_ns):
                self.body.replace("head",h.target,h.source.earliest_ns+INPUT_LIFETIME_NS,now_ns)
                self.last_submitted["head"]=h.source.original;self.committed_sources["head"]=h.source;self._target_frames["head"]=h.frame
                self._record(dict(kind="body_target_commit",identity="head:"+str(h.source.original),channel="head",now_ns=now_ns,source=h.source,source_deadline_ns=h.source.earliest_ns+INPUT_LIFETIME_NS,target=h.target,target_kind="joint_position",target_units="rad",presented_frame=h.frame,stamp=h.stamp,
                    intent_sequence=self._head_receipt[2]if self._head_receipt is not None and self._head_receipt[0]==h.source else None,
                    action_id=self._head_receipt[3]if self._head_receipt is not None and self._head_receipt[0]==h.source else None,region_identity=self.motion_guard.identity))
        # An inactive input cannot become active without a new admitted input.
        # The independent final _enforce still checks loss/expiry and arming.
        if not any(self.body_inputs._active):return
        v=self._body_intent(now_ns)
        if v.source is None:return
        if clock is not None and ((v.torso_active and self.last_submitted["torso"]!=v.source.original)or
                (v.base_active and self.last_submitted["steering"]!=v.source.original)):
            now_ns=clock();self._enforce(now_ns);v=self._body_intent(now_ns)
            if v.source is None:return
        deadline=v.source.earliest_ns+INPUT_LIFETIME_NS
        if v.torso_active and self.last_submitted["torso"]!=v.source.original:
            self.body.replace("torso",(v.lift_m_s,),deadline,now_ns,velocity=True);self.last_submitted["torso"]=v.source.original;self.committed_sources["torso"]=v.source;self._target_frames["torso"]=self.body_frame
            self._record(dict(kind="body_target_commit",identity="torso:"+str(v.source.original),channel="torso",now_ns=now_ns,source=v.source,source_deadline_ns=deadline,target=(v.lift_m_s,),target_kind="joint_velocity",target_units="m/s",
                stamp=self._body_receipt[1]if self._body_receipt is not None and self._body_receipt[0]==v.source else None,
                intent_sequence=v.sequence,action_id=self._body_receipt[3]if self._body_receipt is not None and self._body_receipt[0]==v.source else None,presented_frame=self.body_frame,region_identity=self.motion_guard.identity))
        if v.base_active and self.last_submitted["steering"]!=v.source.original:
            base=self._base_setpoint(v)
            if not base.brake_before_steering:
                self.body.replace("steering",base.steering,deadline,now_ns);self.committed_sources["steering"]=v.source;self._target_frames["steering"]=self.body_frame
                try:self.wheels.replace(base.drive_velocity,deadline,now_ns)
                except ValueError as e:
                    if str(e)!="wheel_twist_change_requires_completed_stop":raise
                    self.wheels.brake()
                self.last_submitted["steering"]=v.source.original
                self._record(dict(kind="body_target_commit",identity="steering:"+str(v.source.original),channel="steering",now_ns=now_ns,source=v.source,source_deadline_ns=deadline,target=base.steering,target_kind="joint_position",target_units="rad",wheel_target=base.drive_velocity,wheel_units="rad/s",
                    stamp=self._body_receipt[1]if self._body_receipt is not None and self._body_receipt[0]==v.source else None,
                    intent_sequence=v.sequence,action_id=self._body_receipt[3]if self._body_receipt is not None and self._body_receipt[0]==v.source else None,presented_frame=self.body_frame,region_identity=self.motion_guard.identity))
    def _interval_fences(self,boundary_ns,now_ns):
        if self.operations.parking:
            if boundary_ns>=self.operations.operation.deadline_ns or not self._park_eligible(boundary_ns):
                self._abort_park_execution("park_interval_authority_expired",now_ns)
            return
        s=self.supervisor
        for n in GROUPS:
            if self.body.mode(n)!="pursuit"and not(n=="steering"and self.wheels.reference.mode=="pursuit"):continue
            source=self.committed_sources[n];frame=self._target_frames[n]
            valid=bool(source is not None and frame is not None and
                source.valid(boundary_ns,s.source_clock_epoch)and source.upper_age(boundary_ns)<INPUT_LIFETIME_NS and
                not s._execution_video_reason(frame,boundary_ns))
            if n in("left","right"):
                latest=s.channels[n].latest;valid=bool(valid and latest is not None and not s._intent_reason(latest,boundary_ns))
            if not valid:
                self._record(dict(kind="guarded_motion_fence",channel=n,reason="original_source_or_frame_expired",now_ns=now_ns,boundary_ns=boundary_ns,source=source,frame=frame))
                self.body.brake(n)
                if n=="steering":self.wheels.brake()
    def _poll_target_ingress(self,now_ns,*,force=False):
        clock=getattr(self,"_admission_clock",None)
        if clock is not None:
            now_ns=clock()
            if not force and now_ns<self._next_target_poll_ns:return False
            # One attempt, with no catch-up. All result admission re-samples
            # after materialization and retains the original worker deadline.
            self._next_target_poll_ns=now_ns+self.ordinary_ingress_period_ns
        self._poll_regions(now_ns);self._poll_ik(now_ns);self._replace_auxiliary(now_ns)
        if force:self._schedule_ik(now_ns)
        return True
    def _poll_regions(self,now_ns):
        if self.region_service is None:return
        self.region_service.poll(now_ns)
        clock=getattr(self,"_admission_clock",None)
        self.region_service.dispatch(now_ns if clock is None else clock())
    def _request_region(self,next_body,now_ns):
        if self.region_service is None or now_ns<self._next_region_request_ns:return
        ordinary=tuple(n for n in GROUPS if self.body.mode(n)=="pursuit")
        if not ordinary:return
        self._next_region_request_ns=now_ns+20_000_000
        self._region_request_serial+=1
        request=self.motion_guard.extension_request(self.body.state,next_body,self._region_request_serial,
            ordinary_groups=ordinary,proactive_span_s=.08,executing_brakes=self._executing_brakes())
        # The boundary is a future physics horizon, never a worker receipt.
        clock=getattr(self,"_admission_clock",None)
        submitted_ns=now_ns if clock is None else clock()
        if request is not None:self.region_service.queue(request,submitted_ns)
        self.region_service.dispatch(submitted_ns)
    def _next_guarded(self,boundary_ns):
        # At most six scoped refusals; an ordinary boundary is not a global fault.
        probes_left=6
        for _ in range(7):
            next_body=self.body.preview(boundary_ns);next_wheels=self.wheels.preview(boundary_ns)
            decision=self._assess(next_body,next_wheels,boundary_ns)
            self._request_region(next_body,boundary_ns)
            if decision.accepted:return next_body,next_wheels,decision
            self.stats["guard_refusals"]+=1
            if not decision.brake_valid:
                self.external_fault("motion_guard_fallback_exhausted",min(boundary_ns,time.monotonic_ns()),dict(reason=decision.reason))
                raise RuntimeError("motion_guard_fallback_exhausted:"+decision.reason)
            # A failed candidate cell may name an already committed brake as
            # its limiting axis. Only ordinary pursuits can be removed here;
            # otherwise the valid fallback would make no progress.
            ordinary=tuple(n for n in GROUPS if self.body.mode(n)=="pursuit")+(("wheels",)if self.wheels.reference.mode=="pursuit"else())
            groups=tuple(n for n in decision.affected_groups if n in ordinary)or ordinary
            active=groups
            if len(active)>1:
                for n in active:
                    if not probes_left:break
                    probes_left-=1
                    candidate=self.body.preview_with_brakes(next_body,(n,))
                    wheel_candidate=self.wheels.preview_with_brake()if n=="wheels"else next_wheels
                    scoped=self._assess(candidate,wheel_candidate,boundary_ns,braking_groups=(n,))
                    if scoped.accepted:groups=(n,);break
            changed=False
            for n in groups:
                if n=="wheels":
                    changed|=self.wheels.reference.mode=="pursuit";self.wheels.brake()
                elif n in GROUPS:
                    changed|=self.body.mode(n)=="pursuit";self.body.brake(n);self._region_holds[n]=dict(reason=decision.reason,cell_id=decision.cell_id,physics_revision=self.plant.revision,boundary_ns=boundary_ns)
                    if n in("left","right"):self.supervisor._brake(n,"motion_region_boundary",self.supervisor._last_now_ns,invalidate=False)
            self.stats["brake_fallbacks"]+=1
            self._record(dict(kind="guarded_motion_refused",reason=decision.reason,groups=groups,brake_valid=True,cell_id=decision.cell_id,now_ns=boundary_ns))
            if not changed:break
        raise RuntimeError("bounded_motion_guard_refusal")
    def _capture_interval_event(self,start,wstart,end,wend,decision,boundary,checked_ns):
        return dict(kind="guarded_motion_interval",interval_id="guard:"+self.body.epoch+":"+str(self.plant.revision+1),
            checked_before_actuation=True,snapshot_capture_phase="after_guard_before_reference_adoption",upcoming_physics_revision=self.plant.revision+1,
            measurement_revision=self.last_observation.revision,measurement_ns=self.last_observation.sample_ns,
            checked_ns=checked_ns,boundary_ns=boundary,operation_phase=self.operations.phase,operation=self.operations.operation,
            executing_brakes={n:dict(program_identity=b.program_identity,elapsed_s=t)for n,(b,t)in self._executing_brakes().items()},
            sources={n:self.committed_sources[n]for n in GROUPS},
            frames=self._target_frames.copy(),source_deadlines={n:self.body.deadline(n)for n in GROUPS},reference_step=self.body._step_index,region_identity=self.motion_guard.identity,
            current_body=_immutable_joint_snapshot(start),next_body=_immutable_joint_snapshot(end),
            current_wheels=_immutable_joint_snapshot(wstart),next_wheels=_immutable_joint_snapshot(wend),
            accepted=decision.accepted,reason=decision.reason,brake_valid=decision.brake_valid,
            cell_id=decision.cell_id,minimum_margin_m=decision.minimum_margin_m,scope=decision.scope,
            ordinary_groups=tuple(n for n in GROUPS if self.body.mode(n)=="pursuit")+
                (("wheels",)if self.wheels.reference.mode=="pursuit"else()))
    def _guarded_interval(self,boundary,owner,work_budget,passive,*,explicit,health_ingress=None,capture=None):
        end,wend,decision=self._next_guarded(boundary)
        captured=None if capture is None else capture(end,wend,decision,boundary)
        if explicit:
            self._prepared_interval_event=captured
            return end,wend,decision,boundary
        # Only authority removals may occur between guard and actuation.
        # Every changed group is removed once; no source or target is renewed here.
        # Subsequent iterations only revoke and re-prove. New targets
        # cannot keep this loop alive.
        for _ in range(7):
            actual=time.monotonic_ns()
            before=(tuple(self.body.mode(n)for n in GROUPS)+(self.wheels.reference.mode,),
                tuple(self.body._revisions.values()),self.wheels.revision)
            authority=(self.supervisor.session_epoch,self.supervisor.stop_generation,self.supervisor.calibration_revision,
                self.operations.generation,self.operations.phase)
            if health_ingress is not None:
                health_ingress(actual)
                # Ingress may admit removals at a later receive time. Re-sample
                # after it returns, as at the other owner ingress boundaries.
                actual=time.monotonic_ns()
            # Always sample after all target/guard and health work, including
            # quiet resultless polls, and enforce complete current authority.
            actual=time.monotonic_ns();self._enforce(actual)
            future=time.monotonic_ns()+2_000_000
            horizon=max(boundary,future)
            if (horizon-self.last_observation.sample_ns>=250_000_000 or
                    (self.supervisor.config_hash,self.supervisor.model_hash,self.supervisor.scene_revision)!=self._region_epoch):
                if self.region_service is not None:self.region_service.invalidate("acquired_context_expired",actual)
                self.external_fault("motion_guard_acquired_context_expired",actual)
                raise RuntimeError("motion_guard_acquired_context_expired_fallback_unproved")
            self._interval_fences(horizon,actual)
            for n in("left","right"):
                if self.supervisor._feedback_reason(n,horizon):self.body.brake(n)
            after=(tuple(self.body.mode(n)for n in GROUPS)+(self.wheels.reference.mode,),
                tuple(self.body._revisions.values()),self.wheels.revision)
            if actual-owner>(100_000_000 if passive else work_budget):
                self.external_fault("body_owner_overrun",actual)
                self.body.brake();self.wheels.brake()
                after=(tuple(self.body.mode(n)for n in GROUPS)+(self.wheels.reference.mode,),
                tuple(self.body._revisions.values()),self.wheels.revision)
            current_authority=(self.supervisor.session_epoch,self.supervisor.stop_generation,self.supervisor.calibration_revision,
                self.operations.generation,self.operations.phase)
            if after==before and current_authority==authority:
                boundary=horizon
                if captured is not None:captured.update(actuation_checked_ns=future-2_000_000,actuation_fenced_ns=future-2_000_000,boundary_ns=boundary)
                self._prepared_interval_event=captured
                return end,wend,decision,boundary
            boundary=horizon;end,wend,decision=self._next_guarded(boundary)
            captured=None if capture is None else capture(end,wend,decision,boundary)
        raise RuntimeError("bounded_guard_authority_recheck")
    def step(self,now_ns=None,*,owner_started_ns=None,control_ingress=None,health_ingress=None):
        previous=getattr(self,"_admission_clock",None)
        self._admission_clock=time.monotonic_ns if now_ns is None else None
        try:
            return self._step(now_ns,owner_started_ns=owner_started_ns,
                control_ingress=control_ingress,health_ingress=health_ingress)
        finally:self._admission_clock=previous
    def _step(self,now_ns=None,*,owner_started_ns=None,control_ingress=None,health_ingress=None):
        if self.closed:raise RuntimeError("body_runtime_closed")
        explicit=now_ns is not None;began=time.monotonic_ns()
        if owner_started_ns is not None and(explicit or type(owner_started_ns)is not int or not 0<=owner_started_ns<=began):
            raise ValueError("valid_body_owner_cycle_start_required")
        for callback in(control_ingress,health_ingress):
            if callback is not None and(explicit or not callable(callback)):raise ValueError("realtime_owner_ingress_required")
        owner=began if owner_started_ns is None else owner_started_ns
        # Ingress can advance authority after the cycle starts. Sample current
        # time here; retain the earlier start only for work and spacing budgets.
        now=began if now_ns is None else now_ns
        if type(now)is not int or now<self.supervisor._last_now_ns:raise ValueError("monotonic_body_owner_clock_required")
        if explicit and(control_ingress is not None or health_ingress is not None):raise ValueError("realtime_ingress_required")
        from .timing_policy import body_owner_budgets
        work_budget,gap_budget=body_owner_budgets(self.profile.raw)
        cycle_start=now if explicit else owner
        if self._last_owner_start is not None:
            gap=cycle_start-self._last_owner_start;self.stats["max_start_gap_ns"]=max(self.stats["max_start_gap_ns"],gap)
            if gap>(100_000_000 if self.last_cycle_motor_off_passive else gap_budget):self.external_fault("body_owner_start_gap",now)
        self._last_owner_start=cycle_start;cpu=time.thread_time_ns();stages={};last=time.monotonic_ns()
        def mark(n):
            nonlocal last
            t=time.monotonic_ns();stages[n]=stages.get(n,0)+t-last;last=t
        self._observe(self.plant.observe(now));mark("observe")
        self._refresh_disabled_hold(now);self._enforce(now);mark("authority")
        self._poll_target_ingress(now,force=True);mark("target_ingress")
        reference_start=now;passive=self._motor_off_passive()
        for i in range(self.physics_steps):
            # Realtime target admission precedes guard preparation; current
            # input and removals are received at its final authority fence.
            actuation=now+i*2_000_000 if explicit else time.monotonic_ns()
            if explicit:self._enforce(actuation)
            self._poll_target_ingress(actuation)
            mark("authority_and_targets")
            passive=passive and self._motor_off_passive()
            if not explicit and actuation-owner>(100_000_000 if passive else work_budget):self.external_fault("body_owner_overrun",actuation)
            boundary=max(actuation+2_000_000,reference_start+(i+1)*2_000_000)
            if explicit:
                self._interval_fences(boundary,actuation)
                for n in("left","right"):
                    if self.supervisor._feedback_reason(n,boundary):self.body.brake(n)
            checked_ns=actuation if explicit else time.monotonic_ns()
            start,wstart=self.body.state,self.wheels.state
            end,wend,decision,boundary=self._guarded_interval(boundary,owner,work_budget,passive,
                explicit=explicit,health_ingress=health_ingress,
                capture=lambda end,wend,decision,boundary:self._capture_interval_event(start,wstart,end,wend,decision,boundary,checked_ns))
            mark("region_guard_and_reference")
            interval_event=self._prepared_interval_event
            self.body.adopt(boundary);self.wheels.adopt(boundary)
            measured=self.plant.advance_interval(start,end,wstart,wend)if self.plant.support_enabled else self.plant.step()
            if explicit:measured=self.plant._body_observation(self.plant.observe(now+(i+1)*2_000_000))
            self._observe_substep(measured.original,final=i==self.physics_steps-1);mark("physics_and_observation")
            # Exact pre-actuation objects above are immutable. Serialize only AFTER
            # the physical interval, so a logging stall cannot delay this actuation.
            interval_event.update(recorded_after_physics_revision=measured.original.revision,
                recorded_after_measurement_ns=measured.original.sample_ns)
            self._record(interval_event);mark("completed_interval_originals")
            checked=self.guard.check(measured,end,wend)
            if not checked.accepted:self.external_fault("body_measured_constraints",measured.original.sample_ns,dict(reasons=checked.reasons,values=checked.values))
            self._update_measured_rest(measured,checked.accepted)
            park=self.operations.parking
            self.operations.update(measured.original.sample_ns,eligible=bool(self._park_eligible(measured.original.sample_ns)),continuity=self._continuity(),references_at_rest=self.body.at_rest and self.wheels.at_rest)
            if park and not self.operations.parking:self._record(dict(kind="body_operation_ended",phase=self.operations.phase,reason=self.operations.reason,now_ns=measured.original.sample_ns,operation=self.operations.operation,support_enabled=self.plant.support_enabled))
            mark("measured_guards")
            if self.substep_sink is not None:self.substep_sink(measured,end,wend,self)
            self.stats["substeps"]+=1
        if control_ingress is not None:control_ingress(time.monotonic_ns())
        end_ns=self.last_observation.sample_ns if explicit else time.monotonic_ns()
        self._enforce(end_ns);self._poll_regions(end_ns);self._poll_ik(end_ns)
        self.tick_index+=1;self.last_cycle_motor_off_passive=bool(passive and self._motor_off_passive())
        elapsed=time.monotonic_ns()-owner;self.stats["max_owner_ns"]=max(self.stats["max_owner_ns"],elapsed)
        self._record(dict(kind="body_cycle",tick=self.tick_index,owner_started_ns=owner,owner_elapsed_ns=elapsed,explicit_virtual_clock=explicit,
            observation_ns=self.last_observation.sample_ns,revision=self.plant.revision,thread_cpu_ns=time.thread_time_ns()-cpu,
            stages_wall_ns=stages,operation=self.operations.phase,operation_reason=self.operations.reason,label=self.status_label,
            motor_off_passive=self.last_cycle_motor_off_passive,base_phase=self.base.phase,measured_rest_since_ns=self.measured_rest_since_ns,
            measured_rest_since_simulation_s=self.measured_rest_since_simulation_s,modes={n:self.body.mode(n)for n in GROUPS},
            motion_policy=self.configuration.motion_policy,region_identity=self.motion_guard.identity))
        for n,v in stages.items():self.stats["stage_max_wall_ns"][n]=max(self.stats["stage_max_wall_ns"].get(n,0),v)
        if not explicit and elapsed>(100_000_000 if self.last_cycle_motor_off_passive else work_budget):self.external_fault("body_owner_overrun",end_ns)
        return self.last_observation
