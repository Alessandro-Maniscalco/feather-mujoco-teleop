"""Prospective sole complete-body MuJoCo owner, not an admitted app profile.

Protocol, source leases, operations and all actuator writes meet in this owner.
Ordinary IK, generation and path geometry run in owned workers. Fresh Enable
may perform only a bounded stationary-hold proof before restoring support.
The operator entry point must separately qualify recording/recovery/capture and
the complete normal-motion/fault/timing course before enabling this path.
"""
from collections import deque
from dataclasses import dataclass,replace
import math,time
from pathlib import Path
import numpy as np
from .actions import ActionDispatcher
from .body_configuration import BodyConfiguration
from .body_dynamics import BodyMeasuredGuard
from .body_groups import GROUPS,INDICES
from .body_batch import GroupTarget
from .body_head import BodyHead
from .body_inputs import BodyInputGate
from .body_operations import BodyOperations
from .body_references import BodyReferences
from .body_drive import BaseKinematics
from .body_geometry import BodyGeometry
from .body_planning import planning_factory
from .wheel_references import WheelReferences
from .domain import Supervisor,SourceTime,Observation,Candidate,MotionMode,INPUT_LIFETIME_NS
from .media import CaptureRegistry
from .motion import JointState,PolynomialTrajectory,PolynomialPhase
from .source_history import SourceHistory,expiry as history_expiry
from .history_codec import encode_history
from .workers import LatestWorker,Job
from .y_gesture import EnableDisableRequest


# At most eight double-precision angular rounding units; never a tracking
# tolerance. Original source deadlines and all other admission gates remain.
HEAD_COMMAND_ROUNDOFF_RAD=8*math.ulp(1.)

@dataclass
class PendingBodyJob:
    identity: str
    channel: str
    snapshot: object
    wheel_snapshot: object
    submitted_ns: int
    worker_deadline_ns: int
    cutoff_ns: int
    context: tuple
    deadlines: dict
    sources: dict
    frames: dict
    intent: object = None
    token: object = None
    deferred_result: object = None
    intents: tuple = ()
    command_values: tuple = ()
    unchanged_source_lags: tuple = ()
    head_source_lag_ns: int | None = None
    independent_recovery: bool = False
    optional_head: dict | None = None
    fresh_head_retry: bool = False


class BodyRuntime:
    """Single caller only; all methods share the same owning thread/process.

    `workers=False` permits only stationary/lifecycle tests or explicit test
    injection through the same admission path. It never computes a proposal in
    step(). `qualified` stays false until the expanded acceptance gates pass.
    """
    qualified=False
    neck=None

    def __init__(self,configuration,*,robot_id='carm03-body-mujoco-v2',
                 source_clock_epoch='unbound-body-source',workers=True,trace=None,worker_archive_dir=None):
        if type(configuration)is not BodyConfiguration or type(workers)is not bool:
            raise ValueError('exact_prospective_body_owner_configuration_required')
        if type(self)is BodyRuntime and configuration.motion_policy!='certified_segments_v1':
            raise ValueError('guarded_motion_requires_explicit_runtime_factory')
        self.configuration=configuration
        self.profile,self.body_profile,self.dynamics,_=configuration.load()
        self.plant=configuration.plant();self.model=self.plant.model
        self.geometry=configuration.geometry(self.model);self.validator=self.geometry.validator(self.body_profile)
        self.registry=CaptureRegistry();self.trace=trace;self.events=deque(maxlen=256)
        self.supervisor=Supervisor(robot_id=robot_id,config_hash=configuration.identity,model_hash=self.model.identity,
            source_clock_epoch=source_clock_epoch,plant_clock_epoch='local-monotonic',resolve_capture=self.registry.resolve,
            stationary_velocity=self.profile.raw['stationary_velocity_rad_s'],require_enable=True,
            candidate_admission_policy=self.profile.raw['candidate_admission_policy'],
            source_clock_rate_bound_ppm=self.profile.raw['source_clock_rate_bound_ppm'],
            submission_policy=('complete_bilateral_v1'if configuration.scheduling_policy in('end_cycle_bilateral_v1','end_cycle_complete_batch_v1')else'single_v1'),
            execution_video_policy=self.profile.raw.get('execution_video_policy','intent_frame_v1'),
            presentation_policy=('admitted_intent_witness_v1'if self.profile.raw.get('operator_streaming_policy')=='acquired_input_frame_witness_v1'else'explicit_action_v1'))
        initial=self.plant._body_observation(self.plant.observe())
        self.body=BodyReferences(JointState.create(initial.body.position),self.body_profile,self.model.identity,
            proof_model_identity=self.geometry.proof_identity)
        self.wheels=WheelReferences(JointState.create(initial.wheels.position),self.dynamics.wheels,
            max_activation_s=4*self.body_profile.executor_period_s)
        self.operations=BodyOperations(self.supervisor,self.plant,**(dict(diagnostic_motor_off=True)if "operator_image_detail"in self.profile.raw else{}))
        self.head=BodyHead(self.supervisor,self.body_profile,lambda:self.last_observation.qpos[self.plant.body_qids[14:16]])
        self.body_inputs=BodyInputGate(configuration.controls,source_clock_epoch)
        self.base=self._new_base()
        self.guard=BodyMeasuredGuard(self.plant,self.dynamics,initial,backend=configuration.guard_backend)
        self.last_observation=initial.original;self.observation_sequence=0
        self.history_clock_rate_bound_ppm=self.profile.raw['source_clock_rate_bound_ppm']
        # Position IK uses the newest cumulative goal, never a fitted rate.
        # Keep the original wire window in the route; only rate mode owns this
        # separate mutable numerical state.
        self._source_histories=({side:SourceHistory(clock_rate_bound_ppm=self.history_clock_rate_bound_ppm)
            for side in ('left','right')}if configuration.arm_control_policy=='resolved_rate_v1'else{})
        self.supervisor.auxiliary_rest_check=self.at_rest
        self.supervisor.auxiliary_motion_mode=self._motion_mode
        self.actions=None;self.body_frame=None;self.body_continuity=((0,0),(0,0))
        self.period_ns=round(self.body_profile.executor_period_s*1e9)
        self.physics_dt=self.body_profile.physics_period_s;self.physics_steps=round(self.period_ns/(self.physics_dt*1e9))
        self.tick_index=0;self.serial=0;self.pending=None;self.workers={};self.closed=False
        self.last_submitted={name:None for name in GROUPS};self.committed_sources={name:None for name in GROUPS}
        self.last_commit_identity='startup'
        self._cursor=0;self._last_owner_start=None;self._guard_latched=set();self.substep_sink=None
        self.last_cycle_motor_off_passive=False
        self._body_fallback=False
        self._bilateral_cooldown=0
        self._isolated_arm_fallback=set()
        self._arm_recovery=None
        self._head_retry=None
        self._arm_coverage_priority_used=False
        self._late_workers={}
        self._park_retries=0
        self._park_stage=None
        self._park_health_origin=None
        self._offer_errors={}
        self._disabled_hold_checked_ns=None;self._disabled_hold_generation=0
        self._base_source_checked=None
        self.measured_rest_since_ns=None;self.measured_rest_since_simulation_s=None
        self._rest_revision=initial.original.revision;self._rest_sample_ns=initial.original.sample_ns
        self.stats=dict(jobs=0,commits=0,rejections=0,late=0,trace_losses=0,guard_faults=0,
            substeps=0,max_owner_ns=0,max_start_gap_ns=0,offer_refusals=0,stage_max_wall_ns={},arm_commits={'left':0,'right':0})
        # Startup can perform a full proof before it exposes any control loop.
        hold=PolynomialTrajectory(self.body_profile.executor_period_s,tuple((PolynomialPhase(self.body_profile.executor_period_s,float(q),0.,0.,0.),)for q in initial.body.position))
        self.certificate=self.validator.validate_scheduled(hold,initial.original.qpos,
            deadline_ns=time.monotonic_ns()+2_000_000_000)
        if not self.certificate.accepted:raise ValueError('complete_body_startup_hold_not_proved')
        self.preflight_admitted=True
        self._observe(initial.original)
        if workers:
            try:
                from .worker_archive import DISK_POLICY
                archive_options=dict(storage_policy=DISK_POLICY,max_jobs=(1<<63)-1,
                    max_bytes=512*1024**2,min_free_bytes=8*1024**3)
                for side in ('left','right','body'):
                    self.workers[side]=LatestWorker(planning_factory,configuration,side,
                        name='teleop-v2-body-plan-'+side,
                        archive_dir=None if worker_archive_dir is None else Path(worker_archive_dir)/side,
                        archive_options=archive_options)
            except BaseException:
                self.close();raise
        self._record(dict(kind='body_startup',configuration=configuration.identity,model=self.model.identity,
            base_steering_entry_policy=self.base.stop_policy,
            qualified=False,operation=self.operations.phase,certificate=self.certificate,guard_backend=self.guard.backend_diagnostics))

    def _new_base(self):
        return BaseKinematics(self.model,self.body_profile,self.dynamics.wheels,
            stop_policy=self.profile.raw.get('base_steering_entry_policy','full_state_rest_v1'))

    def _record(self,event):
        self.events.append(event)
        if self.trace is not None:
            try:self.stats['trace_losses']+=self.trace.record(event)is False
            except Exception:self.stats['trace_losses']+=1

    def dispatcher(self,select):
        if self.actions is not None:raise ValueError('one_owned_action_dispatcher_required')
        self.actions=ActionDispatcher(self.supervisor,select=select,head_handler=self.head.accept,
            body_handler=self.accept_body,body_fence_handler=self._body_health_loss,operation_handler=self.request_operation,
            park_health_handler=(self._park_health_continuity if
                self.profile.raw.get('park_health_continuity_policy')=='captured_true_edges_original_200ms_v1'else None),
            state_witness_policy=self.profile.raw.get('operator_state_witness_policy'),
            ingress_policy=self.profile.raw.get('operator_ingress_policy'),
            handoff_witness_policy=self.profile.raw.get('operator_handoff_witness_policy'),
            physical_continuity_policy=self.profile.raw.get('physical_state_continuity_policy','strict_generation_v1'))
        return self.actions

    def retire_dispatcher(self,dispatcher):
        """Rebind only after the data-recovery owner has fenced this session."""
        if (dispatcher is not self.actions or self.supervisor.healthy or
                self.supervisor.connected and not self.supervisor.stop_latched):
            raise ValueError('dispatcher_retirement_requires_exact_fenced_session')
        self._retire('operator_dispatcher_retired')
        self.body.brake();self.wheels.brake();self.head.withdraw();self.body_inputs.withdraw()
        self.base.withdraw();self._base_source_checked=None;self.actions=None

    def _body_health_loss(self,channel,now_ns,*,arming_only=False):
        self.body_inputs.withdraw(channel)
        if arming_only:return
        if self.operations.parking:
            self.operations.abort('park_authority_or_health_lost',now_ns)
            self.body.brake();self.wheels.brake();self._retire('park_completed_or_aborted')
            self._record(dict(kind='body_operation_ended',phase=self.operations.phase,reason=self.operations.reason,
                now_ns=now_ns,operation=self.operations.operation,support_enabled=self.plant.support_enabled))

    def _continuity(self):
        if self.actions is None:return(0,0,0)
        return tuple(self.actions._cursors[name].edge_generation if name in self.actions._cursors else 0
            for name in ('focus:global','tracking:left','tracking:right'))

    def _body_context(self):return(*self.operations.context(),self.operations.generation)

    def _context(self):
        s=self.supervisor
        return(s.owner,*self._body_context(),s.coupled_revision,self._continuity(),
            s.stamp('left')if s.session_epoch else None,s.stamp('right')if s.session_epoch else None)

    def _operation_eligible(self,now_ns):
        return self.actions is not None and self.actions._operation_eligible(now_ns)

    def _park_eligible(self,now_ns):
        """Health continuity across ONLY this acknowledged local Disable.

        Disable deliberately increments calibration revision. It must revoke
        teleop without pretending that the already admitted fresh physical
        focus/tracking observations were lost. Their ORIGINAL200ms expiry and
        actual edge generations still bind the local operation.
        """
        operation=self.operations.operation
        if self.actions is None or not self.operations.parking or operation is None:return False
        old,current=operation.request.context,operation.admitted_context
        if (old[:-1]!=current[:-1]or current[-1]!=old[-1]+1 or
                self.operations.context()!=current or self._continuity()!=operation.continuity or
                not self.operations._healthy(now_ns)):return False
        s=self.supervisor
        for stream in ('focus:global','tracking:left','tracking:right'):
            cursor=self.actions._leases.get(stream)
            if cursor is None or cursor.pressed is not True:return False
            stamp=cursor.stamp
            if ((stamp.session_epoch,cursor.source.clock_epoch,stamp.stop_generation,
                    stamp.config_hash,stamp.model_hash,stamp.scene_revision)!=current[:-1]or
                    stamp.calibration_revision not in(old[-1],current[-1])or
                    not cursor.source.valid(now_ns,s.source_clock_epoch)or cursor.source.upper_age(now_ns)>=INPUT_LIFETIME_NS):
                return False
        return True

    def _park_health_continuity(self,action,expected,source,now_ns):
        """Only exact still-live health edges of this same admitted park.

        Journal internal lease adaptation with unchanged original wire/source
        identity. No new motion, expiry, edge or operation lifetime is created.
        """
        origin=self._park_health_origin
        if (origin is None or self.profile.raw.get('park_health_continuity_policy')!='captured_true_edges_original_200ms_v1'or
                not self.operations.parking or self.operations.operation is not origin[0]or
                self.supervisor.operator_enabled or action.action_type not in('focus','tracking')or
                action.pressed is not True or not self._park_eligible(now_ns)):
            return False
        stream=action.action_type+':'+action.channel
        captured=origin[1].get(stream);lease=self.actions._leases.get(stream)
        if captured is None or lease is None:return False
        old,new,edge,edge_ns=captured
        if (action.stamp!=old or expected!=new or lease.stamp not in(old,new)or
                action.edge_generation!=edge or action.edge_source_ns!=edge_ns or
                lease.pressed is not True or lease.edge_generation!=edge or lease.edge_source_ns!=edge_ns or
                not lease.source.valid(now_ns,self.supervisor.source_clock_epoch)or
                lease.source.upper_age(now_ns)>=INPUT_LIFETIME_NS):
            return False
        self._record(dict(kind='body_park_health_continuity',action_id=action.action_id,
            sequence=action.sequence,stream=stream,source=source,original_stamp=action.stamp,
            internal_lease_stamp=expected,edge_generation=edge,edge_source_ns=edge_ns,
            previous_source=lease.source,now_ns=now_ns,operation_generation=self.operations.generation,
            operation_admitted_ns=origin[0].admitted_ns,operation_deadline_ns=origin[0].deadline_ns))
        return True

    def at_rest(self,now_ns):
        o=self.last_observation
        return bool(o is not None and 0<=now_ns-o.sample_ns<=250_000_000 and
            self.body.at_rest and self.wheels.at_rest and self.plant._at_rest()and
            self.measured_rest_since_ns is not None and self._rest_revision==o.revision and
            o.sample_ns-self.measured_rest_since_ns>=100_000_000 and
            o.simulation_time_s-self.measured_rest_since_simulation_s>=.1-1e-10)

    def _update_measured_rest(self,o,accepted):
        """Continuous actual2ms evidence for every body/wheel/root coordinate."""
        raw=o.original;p=self.plant
        advancing=raw.revision==self._rest_revision+1 and raw.sample_ns>self._rest_sample_ns
        quiet=bool(accepted and self.body.at_rest and self.wheels.at_rest and
            np.all(abs(o.body.velocity)<=p._rest_v)and np.all(abs(o.body.acceleration)<=p._rest_a)and
            np.all(abs(o.wheels.velocity)<=.002)and np.all(abs(o.wheels.acceleration)<=.05)and
            np.all(abs(raw.qvel[:6])<=.002)and np.all(abs(raw.qacc[:6])<=.05))
        if not quiet:
            self.measured_rest_since_ns=self.measured_rest_since_simulation_s=None
        elif (self.measured_rest_since_ns is None or not advancing or
                raw.sample_ns-self._rest_sample_ns>50_000_000):
            self.measured_rest_since_ns=raw.sample_ns;self.measured_rest_since_simulation_s=raw.simulation_time_s
        self._rest_revision=raw.revision;self._rest_sample_ns=raw.sample_ns

    def _motion_mode(self):
        modes=tuple(self.body.mode(n)for n in GROUPS)+(self.wheels.reference.mode,)
        return'braking'if'braking'in modes else'pursuit'if'pursuit'in modes else'hold'

    @property
    def status_label(self):
        s=self.supervisor
        if not s.connected:return'Disconnected'
        if not s.healthy:return'Fault'
        if s.stop_latched:return s.status_label
        if not s.focused:return 'Holding'if self.plant.support_enabled else'Disabled'
        if self.operations.parking:return'Parking'
        if self.operations.phase=='supported_hold':return'Holding'
        if not s.operator_enabled:
            if self.plant.support_enabled:return'Holding'
            return'Parked'if self.operations.phase=='parked_disabled'else'Disabled'
        label=s.status_label
        if label=="Stopping" and s.clock_valid:
            # Ordinary independent-group braking is supported Hold, not a
            # global Stop. A healthy peer may still pursue its finite intent.
            modes=tuple(self.body.mode(n)for n in GROUPS)+(self.wheels.reference.mode,)
            return "Active" if "pursuit" in modes else "Holding"
        return label

    def _retire(self,reason):
        if self.pending is None:return
        if(reason=='activation_missed'and self.pending.deferred_result is None and
                self.configuration.scheduling_policy=='end_cycle_complete_batch_v1'):
            name=('body'if self.pending.channel=='park'else
                'left'if self.pending.channel=='bilateral'else self.pending.channel)
            self._late_workers[name]=self.pending.identity
            self._record(dict(kind='body_worker_result_pending',worker=name,
                identity=self.pending.identity,observed_ns=time.monotonic_ns()))
        if self.pending.channel=='bilateral'and reason!='admitted':self._bilateral_cooldown=2
        if self.profile.raw.get('body_fallback_coupling_policy')=='independent_arms_v1':
            arms=set(self.pending.sources)&{'left','right'}
            if reason=='admitted':self._isolated_arm_fallback.difference_update(arms)
            elif reason in('worker_refused','result_time_or_authority','admission_rejected','activation_missed'):
                self._isolated_arm_fallback.update(arms)
        if (self.profile.raw.get('body_recovery_schedule_policy')=='one_independent_arm_first_then_fair_v1'and
                self.configuration.scheduling_policy=='end_cycle_complete_batch_v1'):
            arms=tuple(side for side in('left','right')if side in self.pending.sources)
            if (reason in('worker_refused','result_time_or_authority','admission_rejected','activation_missed')and
                    arms and len(self.pending.sources)>len(arms)and
                    self.pending.context==self._context()and not self.operations.parking):
                self._arm_recovery=(self.pending.context,arms,self.pending.identity)
            if self.pending.independent_recovery and reason=='admitted'and self.pending.channel=='bilateral':
                self._bilateral_cooldown=0
        if (self.profile.raw.get('body_ordinary_coupling_policy')in('independent_head_fair_v1','optional_head_complete_batch_v1')and
                self.pending.channel=='bilateral'and reason=='worker_refused'):self._arm_recovery=None
        self.supervisor.retire_submitted_candidate(self.pending.token)
        self._record(dict(kind='body_job_retired',identity=self.pending.identity,reason=reason,
            observed_ns=time.monotonic_ns()))
        self.pending=None

    def _enable_hold_proof(self,request,now_ns):
        """No actuation: prove the newly adopted nominal, not its old path.

        This lifecycle-only proof has explicit8/10ms or16/20ms validation/
        total preparation budgets. It may refuse Enable; it cannot extend
        the source lease or compute an ordinary movement in the owner.
        """
        if not self.supervisor.enable_ready(now_ns):return None
        proof_ns,total_ns=((16_000_000,20_000_000)if self.configuration.enable_proof_policy=='stationary_16ms_20ms_v1'else(8_000_000,10_000_000))
        started=time.monotonic_ns();origin=self.plant.data.qpos.copy()
        hold=PolynomialTrajectory(self.body_profile.executor_period_s,tuple((PolynomialPhase(self.body_profile.executor_period_s,float(q),0.,0.,0.),)
            for q in origin[self.plant.body_qids]))
        try:
            certificate=self.validator.validate_scheduled(hold,origin,deadline_ns=started+proof_ns)
        except (ValueError,TimeoutError)as error:
            self._record(dict(kind='body_enable_hold_refused',reason=type(error).__name__,request=request))
            return None
        elapsed=time.monotonic_ns()-started;checked_ns=now_ns+elapsed
        last=self.actions.y_gesture.last if self.actions is not None else None
        source=None if last is None else last['source']
        valid=bool(certificate.accepted and elapsed<=total_ns and
            source is not None and source.original==request.source_original_ns and
            source.valid(checked_ns,self.supervisor.source_clock_epoch)and
            source.upper_age(checked_ns)<INPUT_LIFETIME_NS and
            self._operation_eligible(checked_ns)and self.at_rest(checked_ns)and
            all(self.actions._fresh_state(stream,pressed,checked_ns)for stream,pressed in
                (('neutral:global',True),('grip:left',False),('grip:right',False)))and
            np.array_equal(origin,self.plant.data.qpos)and
            np.array_equal(certificate.origin_qpos,origin)and
            self.validator.drift_valid(certificate,origin,origin[self.plant.body_qids]))
        self._record(dict(kind='body_enable_hold_proof',accepted=valid,request=request,
            checked_ns=checked_ns,elapsed_ns=elapsed,certificate=certificate,
            proof_budget_ns=proof_ns,total_budget_ns=total_ns))
        return certificate if valid else None

    def _refresh_disabled_hold(self,now_ns):
        """Refresh a proved passive nominal without writing any actuator.

        A disabled position servo has no commanded hold to track forever.
        Keep the same tracking and complete geometry envelope around a fresh
        measured nominal, only while the existing envelope and measured rest
        still hold. Enable retains its separate original-input/health proof.
        """
        if self.configuration.disabled_hold_policy!='proved_passive_hold_v1':return False
        if self._disabled_hold_checked_ns is not None and now_ns-self._disabled_hold_checked_ns<1_000_000_000:return False
        s=self.supervisor
        if (self.plant.support_enabled or s.operator_enabled or self.operations.parking or
                not s.healthy or self._guard_latched or self.pending is not None or not self.at_rest(now_ns)):
            return False
        self._disabled_hold_checked_ns=now_ns
        origin=self.last_observation.qpos.copy();old=self.body.state
        if not self.validator.drift_valid(self.certificate,origin,old.position):return False
        started=time.monotonic_ns()
        hold=PolynomialTrajectory(self.body_profile.executor_period_s,tuple((PolynomialPhase(self.body_profile.executor_period_s,float(q),0.,0.,0.),)
            for q in origin[self.plant.body_qids]))
        try:
            certificate=self.validator.validate_scheduled(hold,origin,deadline_ns=started+8_000_000)
        except (ValueError,TimeoutError):return False
        elapsed=time.monotonic_ns()-started;checked_ns=now_ns+elapsed
        if (not certificate.accepted or elapsed>10_000_000 or
                self.plant.support_enabled or s.operator_enabled or self.operations.parking or
                not self.at_rest(checked_ns)or not np.array_equal(origin,self.plant.data.qpos)or
                not np.array_equal(certificate.origin_qpos,origin)or
                not self.validator.drift_valid(certificate,origin,origin[self.plant.body_qids])):
            self._record(dict(kind='body_disabled_hold_refused',now_ns=now_ns,elapsed_ns=elapsed))
            return False
        prior_epoch=self.body.epoch
        nominal=JointState.create(origin[self.plant.body_qids])
        self.body=BodyReferences(nominal,self.body_profile,self.model.identity,proof_model_identity=self.geometry.proof_identity)
        self.certificate=certificate;self._disabled_hold_generation+=1
        self.last_commit_identity='disabled-hold-'+str(self._disabled_hold_generation)
        self.committed_sources={name:None for name in GROUPS}
        self._record(dict(kind='body_disabled_hold_proved',now_ns=now_ns,checked_ns=checked_ns,
            elapsed_ns=elapsed,observation_ns=self.last_observation.sample_ns,
            physics_revision=self.last_observation.revision,prior_body_epoch=prior_epoch,body_epoch=self.body.epoch,
            certificate_identity=self.last_commit_identity,certificate=certificate,
            support_enabled=False,operator_enabled=False,motion_authority=False))
        return True

    def request_operation(self,request,now_ns):
        # Permission only increases after the complete new stationary nominal
        # is proved. A failed/late proof leaves support/references untouched.
        if type(request)is not EnableDisableRequest:return False
        certificate=self._enable_hold_proof(request,now_ns)if request.kind=='enable'else None
        if request.kind=='enable'and certificate is None:return False
        health=(dict((n,self.actions._leases.get(n))for n in('focus:global','tracking:left','tracking:right'))
            if request.kind=='disable'and self.actions is not None and
                self.profile.raw.get('park_health_continuity_policy')=='captured_true_edges_original_200ms_v1'else None)
        if not self.operations.request(request,now_ns,eligible=bool(self._operation_eligible(now_ns)),
                continuity=self._continuity()):return False
        self._park_health_origin=None
        if health is not None:
            # Admission required these exact current TRUE leases. Capture both
            # sides of only this Disable's authority transition.
            captured={}
            for stream,lease in health.items():
                if lease is None:continue
                channel=stream.split(':')[1]
                current=(self.supervisor.stamp(channel)if channel in self.supervisor.channels else
                    replace(self.supervisor.stamp('left'),grab_generation=0))
                captured[stream]=(lease.stamp,current,lease.edge_generation,lease.edge_source_ns)
            self._park_health_origin=(self.operations.operation,captured)
        self._retire('operation_changed');self.body_inputs.withdraw();self.head.withdraw()
        self._park_stage=None
        self._park_retries=0
        if request.kind=='enable':
            body,wheels=self.operations.hold_origin
            self.certificate=certificate
            self.last_commit_identity='enable-hold-'+str(self.operations.generation)
            self.body=BodyReferences(body,self.body_profile,self.model.identity,proof_model_identity=self.geometry.proof_identity)
            self.wheels=WheelReferences(wheels,self.dynamics.wheels,
                max_activation_s=4*self.body_profile.executor_period_s)
            self._isolated_arm_fallback.clear()
            self.last_submitted={name:None for name in GROUPS}
            self.committed_sources={name:None for name in GROUPS}
            for history in self._source_histories.values():history.reset()
            self.base=self._new_base()
            self._base_source_checked=None
        else:
            self.body.brake();self.wheels.brake()
        self._record(dict(kind='body_operation_admitted',request=request,phase=self.operations.phase,
            operation=self.operations.operation,support_enabled=self.plant.support_enabled,
            certificate_identity=self.last_commit_identity,certificate=certificate))
        return True

    def accept_body(self,action,source,frame,now_ns,ready,continuity):
        s=self.supervisor
        if self.body_inputs.clock_epoch!=s.source_clock_epoch:
            self.body_inputs=BodyInputGate(self.configuration.controls,s.source_clock_epoch)
        accepted=self.body_inputs.update(action.body_controls,source,action.sequence,now_ns,
            context=self._body_context(),base_ready=ready[0],torso_ready=ready[1],continuity=continuity)
        if accepted:
            self.body_frame=frame;self.body_continuity=continuity
            s.admit_presented_witness(frame,s.owner,s.session_epoch,now_ns)
        return accepted

    def _body_intent(self,now_ns):
        s=self.supervisor
        common=bool(s.connected and s.operator_enabled and s.calibrated and not s.stop_latched and
            s.healthy and s.focused and s.clock_valid and self.body_frame is not None and
            s._execution_video_reason(self.body_frame,now_ns)is None and
            not any(s._feedback_reason(n,now_ns)for n in s.channels))
        ready=tuple(bool(common and self.actions is not None and
            self.actions._fresh_state('focus:global',True,now_ns)and
            self.actions._fresh_state('tracking:'+side,True,now_ns))for side in ('left','right'))
        continuity=self._continuity()
        tokens=((continuity[0],continuity[1]),(continuity[0],continuity[2]))
        return self.body_inputs.sample(now_ns,context=self._body_context(),base_ready=ready[0],
            torso_ready=ready[1],continuity=tokens)

    def _observe(self,observed):
        self.last_observation=observed;self.observation_sequence+=1;now=observed.sample_ns
        source=SourceTime('local-monotonic',now,now,now+1_000_000_000)
        for name in ('left','right'):
            ix=INDICES[name]
            self.supervisor.observe(Observation(name,self.observation_sequence,(source,)*3,
                tuple(observed.arm_position[ix]),tuple(observed.arm_velocity[ix]),tuple(observed.arm_effort[ix])),now)
            if np.any(abs(observed.arm_acceleration[ix])>self.profile.raw['stationary_acceleration_rad_s2']):
                self.supervisor.invalidate_stationary(name,self.observation_sequence,now,reason='body_measured_acceleration')
            elif self.body.mode(name)=='hold':
                self.supervisor.mark_rest(name,self.observation_sequence,now,braking_reference_complete=True)

    def _base_setpoint(self,intent):
        o=self.last_observation;p=self.plant
        previous=self.base.phase
        result=self.base.coordinated_request(intent.forward_m_s,intent.yaw_rad_s,
            body_reference=self.body.state,wheel_reference=self.wheels.state,
            measured_body=JointState.create(o.qpos[p.body_qids],o.qvel[p.body_dofs],o.qacc[p.body_dofs]),
            measured_wheels=JointState.create(o.qpos[p.wheel_qids],o.qvel[p.wheel_dofs],o.qacc[p.wheel_dofs]),
            root_velocity=o.qvel[:6],root_acceleration=o.qacc[:6])
        if previous!=self.base.phase:
            self._record(dict(kind='body_base_phase',previous=previous,phase=self.base.phase,
                observed_ns=time.monotonic_ns(),evaluated_ns=self.supervisor._last_now_ns,
                measurement_ns=o.sample_ns,physics_revision=o.revision,
                policy=self.base.stop_policy,source=intent.source,
                wheel_reference_velocity=self.wheels.state.velocity.tolist(),
                wheel_reference_acceleration=self.wheels.state.acceleration.tolist(),
                wheel_measured_velocity=o.qvel[p.wheel_dofs].tolist(),root_velocity=o.qvel[:6].tolist()))
        return result

    def _observe_substep(self,observed,*,final):
        """All2ms samples stay current/guarded; publish authority at boundaries.

        A brief intervening movement must ALSO retract a previous rest claim.
        Publish its exact observation immediately in that case. Quiet repeated
        reads may not create fresh rest evidence before the final acquisition.
        No acquisition timestamp is synthesized or moved to receipt time.
        """
        self.last_observation=observed
        retract=False
        for side in ('left','right'):
            channel=self.supervisor.channels[side]
            if not channel.stationary:continue
            ix=INDICES[side]
            if (np.any(abs(observed.arm_velocity[ix])>self.profile.raw['stationary_velocity_rad_s'])or
                    np.any(abs(observed.arm_acceleration[ix])>self.profile.raw['stationary_acceleration_rad_s2'])):
                retract=True;break
        if final or retract:self._observe(observed)

    def external_fault(self,reason,now_ns,details=None):
        if reason not in self._guard_latched:
            self._guard_latched.add(reason);self.stats['guard_faults']+=1
            event=dict(kind='body_fault',reason=reason,now_ns=now_ns,details=details,
                measured=self.last_observation,body_reference=self.body.state,wheel_reference=self.wheels.state,
                context=self._context())
            self._record(event)
            if self.trace is not None and hasattr(self.trace,'fault'):
                try:
                    # The complete original event is already in the stream
                    # and pre-fault window. Link it from the bounded critical
                    # trigger instead of duplicating all measured arrays.
                    link=dict(kind='body_fault_link',original_event_kind='body_fault',reason=reason,now_ns=now_ns,
                        observation_ns=self.last_observation.sample_ns,physics_revision=self.last_observation.revision,
                        last_commit_identity=self.last_commit_identity,context=self._context())
                    self.stats['trace_losses']+=self.trace.fault(reason,link,
                        epoch=self.supervisor.session_epoch or 'startup',material_identity=self.guard.identity)is False
                except Exception:self.stats['trace_losses']+=1
        s=self.supervisor
        if s.connected and not s.stop_latched:s.stop('body-fault:'+reason,s.owner,s.session_epoch,now_ns)
        s.set_health(now_ns,healthy=False)
        self.operations.abort(reason,now_ns);self.body.brake();self.wheels.brake();self.head.withdraw();self.body_inputs.withdraw()
        self._retire(reason)

    def _enforce(self,now_ns):
        s=self.supervisor
        if self.actions is not None:self.actions.tick(now_ns)
        s.tick(now_ns)
        was_parking=self.operations.parking
        self.operations.check(now_ns,eligible=bool(self._park_eligible(now_ns)),continuity=self._continuity())
        if was_parking and not self.operations.parking:
            self.body.brake();self.wheels.brake();self._retire('park_completed_or_aborted')
            self._record(dict(kind='body_operation_ended',phase=self.operations.phase,reason=self.operations.reason,
                now_ns=now_ns,operation=self.operations.operation,support_enabled=self.plant.support_enabled))
        if self.operations.parking:
            self._head_retry=None;return
        common=bool(s.connected and s.operator_enabled and s.calibrated and not s.stop_latched and
            s.healthy and s.focused and s.clock_valid)
        if not common:
            self._head_retry=None
            self.body.brake();self.wheels.brake();self.head.withdraw();self.body_inputs.withdraw()
            self.base.withdraw();self._base_source_checked=None
        else:
            for side in ('left','right'):
                c=s.channels[side]
                if c.latest is None or s._intent_reason(c.latest,now_ns):self.body.brake(side)
            if not self.head.available(self.head.latest,now_ns):self.body.brake('head')
            intent=self._body_intent(now_ns)
            if not intent.base_active:
                self.body.brake('steering');self.wheels.brake();self.base.withdraw();self._base_source_checked=None
            elif self._base_source_checked!=intent.source.original:
                # Only the sole owner admits input, including its bounded
                # end-cycle control read. Recheck each new original, then
                # independently recheck
                # measured/reference state when constructing an offer.
                self._base_source_checked=intent.source.original
                if self._base_setpoint(intent).brake_before_steering:
                    self.body.brake('steering');self.wheels.brake()
                    if self.pending is not None and 'steering'in self.pending.sources:
                        self._retire('base_heading_waits_for_drive_stop')
            if not intent.torso_active:self.body.brake('torso')
        if self._head_retry is not None and (self._head_retry[0]!=self._context()or now_ns>=self._head_retry[2]):self._head_retry=None
        if self.pending is not None and self.pending.context!=self._context():self._retire('authority_or_dependency_changed')

    def _offers(self,now_ns):
        s=self.supervisor;offers={};activation=now_ns+self.period_ns
        if self.operations.parking:
            state=self.body.state;target=self.plant.park_position
            if (np.all(abs(state.position[:17]-target[:17])<=self.body_profile.tracking_error[:17])and
                    max(np.max(abs(state.velocity)),np.max(abs(state.acceleration)))<1e-12):return offers
            deadline=self.operations.operation.deadline_ns
            horizon=min(.2,(deadline-activation)/1e9)
            if horizon<=0:return offers
            names=('left','right','head','torso');stage='concurrent'
            if self.profile.raw.get('operator_park_policy')=='arms_then_head_torso_v1':
                o=self.last_observation
                arms_done=(np.all(abs(state.position[:14]-target[:14])<=self.body_profile.tracking_error[:14])and
                    np.all(abs(state.velocity[:14])<1e-12)and np.all(abs(state.acceleration[:14])<1e-12)and
                    np.all(abs(o.arm_position-target[:14])<=self.body_profile.tracking_error[:14])and
                    np.all(abs(o.arm_velocity)<=self.profile.raw['stationary_velocity_rad_s'])and
                    np.all(abs(o.arm_acceleration)<=self.profile.raw['stationary_acceleration_rad_s2']))
                # Once the arms have settled, retain this operation's second
                # phase. Measured drift/derivative guards remain live; harmless
                # coupling cannot restart the arm phase or renew permission.
                second=self._park_stage=='head_torso'or arms_done
                names=('head','torso')if second else('left','right')
                stage='head_torso'if second else'arms'
            targets={name:GroupTarget('position',tuple(float(x)for x in target[INDICES[name]]),horizon)for name in names}
            offers['park']=dict(targets=targets,deadlines={name:deadline for name in targets},sources={},frames={},intent=None,park_stage=stage)
            return offers
        if s._common_reason():return offers
        for side in ('left','right'):
            intent=s.channels[side].latest
            if intent is None or s._intent_reason(intent,now_ns)or self.last_submitted[side]==(intent.stamp,intent.sequence):continue
            numerical=self.configuration.arm_control_policy=='resolved_rate_v1'
            if numerical:self._source_histories[side].observe(intent,now_ns)
            expiry=history_expiry(intent);ordinary=min(.2,(expiry-activation)/1e9)
            # An arm may use a shorter original finite lease when a complete
            # path plus brake can be proved. The unchanged executor still floors
            # its ordinary permission to whole physics quanta at admission.
            finite=self.profile.raw.get('body_arm_offer_policy')=='finite_original_lease_v1'
            if (ordinary<self.body_profile.physics_period_s if finite else
                    ordinary<=self.body_profile.executor_period_s):continue
            offers[side]=dict(targets={},deadlines={side:expiry},sources={side:intent.source},frames={side:intent.presented_frame},intent=intent,
                ordinary_s=ordinary,source_history=(encode_history(self._source_histories[side].snapshot(),
                    clock_rate_bound_ppm=self.history_clock_rate_bound_ppm)if numerical else None))
        targets={};deadlines={};sources={};frames={}
        head=self.head.latest
        retry=self._head_retry
        same_source_retry=bool(self.profile.raw.get('body_curve_search_policy')=='arm_two_cycle_head_full_body_full_v1'and
            retry is not None and len(retry)==5 and head is not None and
            retry[0]==self._context()and now_ns<retry[2]and now_ns+self.period_ns<retry[4]and
            head.source.original==retry[3])
        if (self.head.available(head,now_ns)and (self.last_submitted['head']!=head.source.original or same_source_retry)and
                not self.body.stationary_at('head',head.target)):
            end=head.source.earliest_ns+INPUT_LIFETIME_NS;duration=min(.2,(end-activation)/1e9)
            if duration>self.body_profile.executor_period_s:
                targets['head']=GroupTarget('position',head.target,duration);deadlines['head']=end;sources['head']=head.source;frames['head']=head.frame
        velocity=self._body_intent(now_ns);wheel=None
        if velocity.source is not None:
            source=velocity.source;end=source.earliest_ns+INPUT_LIFETIME_NS;duration=min(.2,(end-activation)/1e9)
            if duration>self.body_profile.executor_period_s:
                if velocity.torso_active and self.last_submitted['torso']!=source.original:
                    targets['torso']=GroupTarget('velocity',(velocity.lift_m_s,),duration)
                    deadlines['torso']=end;sources['torso']=source
                    frames['torso']=self.body_frame
                if velocity.base_active and self.last_submitted['steering']!=source.original:
                    base=self._base_setpoint(velocity)
                    if not base.brake_before_steering:
                        targets['steering']=GroupTarget('position',tuple(float(x)for x in base.steering),duration)
                        deadlines['steering']=end;sources['steering']=source
                        frames['steering']=self.body_frame
                        wheel=dict(wheel_velocity=base.drive_velocity,wheel_ordinary_s=duration)
        if targets:offers['body']=dict(targets=targets,deadlines=deadlines,sources=sources,frames=frames,intent=None,**(wheel or {}))
        return offers

    def _schedule(self,now_ns,*,auxiliary_only=False,head_retry_steps=None):
        if self.pending is not None:return
        # Finite arm coverage and the fair cursor give head a regular one-cycle
        # forecast. Zero-lead head work has only accidental inter-cycle slack:
        # a valid result can miss before its unchanged worker deadline, then
        # replenish arm priority without serving head. Keep that regular turn.
        finite_head=(self.profile.raw.get('body_arm_offer_policy')=='finite_original_lease_v1'and
            self.profile.raw.get('body_auxiliary_submission_policy')=='completed_boundary_head_pipeline_v1')
        if auxiliary_only and (finite_head or self._arm_coverage_priority_used):return
        retry=self._head_retry
        if retry is not None and (retry[0]!=self._context()or now_ns>=retry[2]):
            self._head_retry=None;retry=None
        if head_retry_steps is not None:
            latest=self.head.latest
            if (type(head_retry_steps)is not int or not 0<head_retry_steps<self.physics_steps or
                    auxiliary_only or retry is None or len(retry)not in(4,5) or
                    self.configuration.scheduling_policy!='end_cycle_complete_batch_v1'or
                    self.operations.parking or
                    self.profile.raw.get('body_curve_search_policy')!='arm_two_cycle_head_full_body_full_v1'or
                    latest is None or latest.source.original<=retry[3]):return
        offers=self._offers(now_ns)
        if head_retry_steps is not None:
            body=offers.get('body')
            if body is None or 'head'not in body['targets']:return
            offers={'body':{key:{'head':body[key]['head']}for key in('targets','deadlines','sources','frames')}}
            offers['body']['intent']=None
        if auxiliary_only:
            if (self.profile.raw.get('body_auxiliary_submission_policy')not in('completed_boundary_pipeline_v1','completed_boundary_head_pipeline_v1')or
                    self.operations.parking):return
            offers={name:offer for name,offer in offers.items()if name=='body'}
            if self.profile.raw.get('body_auxiliary_submission_policy')=='completed_boundary_head_pipeline_v1':
                body=offers.get('body')
                if body is None or 'head'not in body['targets']:return
                offers={'body':{**body,**{key:{'head':body[key]['head']}for key in('targets','deadlines','sources','frames')}}}
                offers['body'].pop('wheel_velocity',None);offers['body'].pop('wheel_ordinary_s',None)
        if not offers:return
        complete=self.configuration.scheduling_policy=='end_cycle_complete_batch_v1'and not self.operations.parking
        bilateral=self.configuration.scheduling_policy in('end_cycle_bilateral_v1','end_cycle_complete_batch_v1')and not self.operations.parking
        recovery=();recovery_origin=None
        if (complete and self.profile.raw.get('body_recovery_schedule_policy')=='one_independent_arm_first_then_fair_v1'and
                self._arm_recovery is not None and self._arm_recovery[0]==self._context()):
            recovery=tuple(side for side in self._arm_recovery[1]if side in offers)
            recovery_origin=self._arm_recovery[2]
        else:self._arm_recovery=None
        pair_worker=self.workers.get('left')
        pair_available=bool(pair_worker is not None and pair_worker.ready.is_set()and
            pair_worker.process.exitcode is None and 'left'not in self._late_workers)
        if bilateral and pair_available and (not self._bilateral_cooldown or set(recovery)=={'left','right'})and all(side in offers for side in ('left','right')):
            left,right=offers.pop('left'),offers.pop('right')
            offers['bilateral']=dict(targets={},deadlines={**left['deadlines'],**right['deadlines']},
                sources={**left['sources'],**right['sources']},frames={**left['frames'],**right['frames']},intent=None,
                arm_intents=(left['intent'],right['intent']),
                arm_ordinary_s={'left':left['ordinary_s'],'right':right['ordinary_s']})
        batched=self.configuration.scheduling_policy in('arm_body_batch_v1','end_cycle_arm_body_batch_v1','end_cycle_complete_batch_v1')and not self.operations.parking
        if batched and 'body'in offers:
            if self._body_fallback and not recovery:
                # A failed arm solve cannot indefinitely starve head/body.
                order=(('body',)+tuple(n for n in ('left','right','body')if n!='body')
                    if complete else('body',))
            else:
                auxiliary=offers['body']
                arms=[side for side in ('left','right','bilateral')if side in offers]
                # Complete-batch scheduling retains auxiliary as its own fair
                # offer. A new head/body command must not make an otherwise
                # fresh arm proposal inherit its independent lag/deadline, or
                # spend the arm's activation budget synthesizing wheel motion.
                # Every worker still proves ALL unchanged finite group paths;
                # nothing is stripped from a computed coupled certificate.
                isolate=(complete and(self.profile.raw.get('body_ordinary_coupling_policy')in('independent_auxiliary_fair_v1','independent_head_fair_v1','optional_head_complete_batch_v1')or
                    self.profile.raw.get('body_fallback_coupling_policy')=='independent_arms_v1'and
                    (set(arms)&self._isolated_arm_fallback or
                        'bilateral'in arms and self._isolated_arm_fallback)))
                if complete and not recovery and self.profile.raw.get('body_ordinary_coupling_policy')=='independent_head_fair_v1':
                    # The head keeps its independent60ms source law. Drive/lift
                    # use the regular arm proof's complete40ms work window;
                    # unchanged groups still receive a complete braking proof.
                    for side in arms:
                        if(side in self._isolated_arm_fallback or side=='bilateral'and self._isolated_arm_fallback):continue
                        for key in ('targets','deadlines','sources','frames'):
                            offers[side][key]={**offers[side][key],**{g:v for g,v in auxiliary[key].items()if g!='head'}}
                        for key in ('wheel_velocity','wheel_ordinary_s'):
                            if key in auxiliary:offers[side][key]=auxiliary[key]
                if complete and not recovery and self.profile.raw.get('body_ordinary_coupling_policy')=='optional_head_complete_batch_v1':
                    # One regular job carries drive/lift. A second, independently
                    # certified whole graph may also carry head; stale head can
                    # never invalidate the first complete arm/body certificate.
                    eligible=[side for side in arms if not(side in self._isolated_arm_fallback or
                        side=='bilateral'and self._isolated_arm_fallback)]
                    for side in eligible:
                        for key in ('targets','deadlines','sources','frames'):
                            offers[side][key]={**offers[side][key],**{g:v for g,v in auxiliary[key].items()if g!='head'}}
                        for key in ('wheel_velocity','wheel_ordinary_s'):
                            if key in auxiliary:offers[side][key]=auxiliary[key]
                        if 'head'in auxiliary['targets']:
                            offers[side]['optional_head']={key:auxiliary[key]['head']for key in('targets','deadlines','sources','frames')}
                            offers[side]['optional_head']['command_value']=self._command_value('head')
                    if eligible:offers.pop('body')
                if not isolate:
                    for side in arms:
                        offer=offers[side]
                        for key in ('targets','deadlines','sources','frames'):
                            offer[key]={**offer[key],**auxiliary[key]}
                        for key in ('wheel_velocity','wheel_ordinary_s'):
                            if key in auxiliary:offer[key]=auxiliary[key]
                    if arms:offers.pop('body')
                # During explicit independent fallback, retain body as its own
                # fair offer. The worker proves unchanged auxiliary forecasts;
                # no group is removed from an already computed certificate.
                order=tuple(('left','right','body')[(self._cursor+i)%3]for i in range(3))
        else:
            order=('park',)if self.operations.parking else tuple(('left','right','body')[(self._cursor+i)%3]for i in range(3))
        if bilateral and 'bilateral'in offers:
            order=(('body','bilateral')if complete and self._body_fallback and 'body'in offers else
                ('body','bilateral')if self._cursor==2 else('bilateral','body'))
        recovery_channels=(('bilateral',)if recovery and 'bilateral'in offers else
            tuple(side for side in order if side in recovery))
        if recovery_channels:
            order=recovery_channels+tuple(side for side in order if side not in recovery_channels)
        fresh_head=bool(self.profile.raw.get('body_curve_search_policy')=='arm_two_cycle_head_full_body_full_v1'and
            not auxiliary_only and retry is not None and 'body'in offers and
            'head'in offers['body']['targets'])
        if fresh_head:
            # One newly identified head-only job may follow an obsolete,
            # reference-refused or completed-expiry head result. It uses a
            # still-valid original input/deadline and the normal full
            # proof/admission path; a failed retry cannot request another.
            body=offers['body']
            offers['body']={key:{'head':body[key]['head']}for key in('targets','deadlines','sources','frames')}
            offers['body']['intent']=None
            order=('body',)+tuple(n for n in order if n!='body')
        coverage_priority=()
        if (complete and not auxiliary_only and not recovery_channels and not fresh_head and
                not self._body_fallback and order[0]=='body'and
                self.profile.raw.get('body_arm_offer_policy')=='finite_original_lease_v1'and
                self.profile.raw.get('body_ordinary_coupling_policy')=='independent_head_fair_v1'and
                not self._arm_coverage_priority_used):
            from .timing_policy import body_owner_budgets
            wall_coverage_ns=2*body_owner_budgets(self.profile.raw)[1]
            # A body-first slot delays the next arm adoption by TWO physics
            # cycles in progress, and two declared start-gap ceilings in wall
            # time. One fresh arm opportunity may precede it when a retained
            # finite reference cannot cover that delay. This grants no lease:
            # normal source, proof, activation and authority checks remain.
            coverage_priority=tuple(channel for channel in order if channel!='body'and
                channel in offers and any(
                    self.body.mode(side)!='pursuit'or
                    self.body._refs[side].pursuit_budget_ns<2*self.period_ns or
                    self.body.deadline(side)-now_ns<wall_coverage_ns
                    for side in ('left','right')if side in offers[channel]['sources']))
            if coverage_priority:
                order=coverage_priority+tuple(channel for channel in order if channel not in coverage_priority)
        for channel in order:
            if channel not in offers:continue
            name='body'if channel=='park'else'left'if channel=='bilateral'else channel
            if name in self._late_workers:continue
            worker=self.workers.get(name)
            if worker is None or not worker.ready.is_set()or worker.process.exitcode is not None:continue
            offer=offers[channel]
            activation_cycles=0 if auxiliary_only else self.configuration.park_activation_cycles if channel=='park'else 1
            delay_ns=(head_retry_steps*round(self.body_profile.physics_period_s*1e9)
                if head_retry_steps is not None else self.period_ns*activation_cycles);delay_s=delay_ns/1e9
            snapshot=self.body.snapshot(now_ns,delay_s);ws=self.wheels.snapshot(now_ns,delay_s)
            self.serial+=1;identity=channel+':'+str(self.serial)
            # A tail auxiliary job forecasts ZERO additional physics. The
            # original one-period worker cap is independent of that lead; it
            # may only adopt while this exact boundary is still unchanged.
            deadline=now_ns+(self.period_ns if auxiliary_only or head_retry_steps is not None else delay_ns)
            payload=dict(offer,references=dict(snapshot.contexts),wheel_snapshot=ws,qpos=self.last_observation.qpos,
                submitted_ns=now_ns,delay_s=delay_s,deadline_ns=deadline)
            if not worker.submit(Job(identity,deadline,payload)):
                if channel=='bilateral':self._bilateral_cooldown=2
                self.stats['offer_refusals']+=1;reason=getattr(worker,'last_submission_error','offer_refused')
                if self._offer_errors.get(channel)!=reason:
                    self._offer_errors[channel]=reason
                    self._record(dict(kind='body_offer_refused',channel=channel,reason=reason,
                        identity=identity,now_ns=now_ns))
                if head_retry_steps is not None:self._head_retry=None
                continue
            self._offer_errors[channel]=None
            cutoff=deadline+self.period_ns
            if (self.profile.raw.get('body_arm_offer_policy')=='finite_original_lease_v1' and
                    channel in ('left','right','bilateral')):
                # Short ordinary paths shrink admission authority; a nominal
                # two-period cutoff may never outlive an original arm lease.
                cutoff=min(cutoff,*(offer['deadlines'][s]for s in('left','right')if s in offer['deadlines']))
            if (fresh_head and len(retry)==5 and channel=='body'and
                    offer['sources']['head'].original==retry[3]):
                # Re-proving the same intent cannot renew its parent's
                # admission window. A genuinely new input has its own lease.
                cutoff=min(cutoff,retry[4])
            pending=PendingBodyJob(identity,channel,snapshot,ws,now_ns,deadline,cutoff,
                self._context(),offer['deadlines'],offer['sources'],offer['frames'],offer['intent'])
            pending.independent_recovery=channel in recovery_channels
            pending.optional_head=offer.get('optional_head')
            pending.fresh_head_retry=fresh_head and channel=='body'
            self._head_retry=None
            if pending.fresh_head_retry:self._record(dict(kind='body_head_fresh_retry',identity=identity,
                from_identity=retry[1],submitted_ns=now_ns,source=offer['sources']['head'],
                source_deadline_ns=offer['deadlines']['head'],activation_step=snapshot.activation_step,
                activation_lead_ns=delay_ns,midcycle=head_retry_steps is not None))
            # One successful submission consumes the opportunity, including a
            # body-only fallback when captured arm roles are unavailable.
            self._arm_recovery=None
            if self.profile.raw.get('unchanged_body_command_policy')=='original_200ms_v1':
                pending.command_values=tuple((g,self._command_value(g))for g in pending.sources if g not in('left','right'))
            if channel=='bilateral':
                pending.intents=offer['arm_intents']
                pending.token=self.supervisor.register_submitted_batch(identity,pending.intents,self.tick_index+1,
                    deadline,pending.cutoff_ns,self.supervisor.coupled_revision,snapshot.key,now_ns)
                for intent in pending.intents:self.last_submitted[intent.channel]=(intent.stamp,intent.sequence)
                if complete and len(offer['sources'])>2:self._body_fallback=True
            elif channel in ('left','right'):
                pending.token=self.supervisor.register_submitted_candidate(identity,offer['intent'],self.tick_index+1,
                    deadline,pending.cutoff_ns,self.supervisor.coupled_revision,snapshot.key,now_ns)
                self.last_submitted[channel]=(offer['intent'].stamp,offer['intent'].sequence)
                if batched and len(offer['sources'])>1:self._body_fallback=True
                if bilateral and self._bilateral_cooldown:self._bilateral_cooldown-=1
            else:
                self._body_fallback=False
            for group,source in offer['sources'].items():
                if group not in ('left','right'):self.last_submitted[group]=source.original
            self.pending=pending;self.stats['jobs']+=1
            if channel in coverage_priority:
                self._arm_coverage_priority_used=True
                self._record(dict(kind='body_arm_coverage_priority',identity=identity,
                    channel=channel,submitted_ns=now_ns,
                    retained={side:dict(mode=self.body.mode(side),deadline_ns=self.body.deadline(side),
                        pursuit_budget_ns=self.body._refs[side].pursuit_budget_ns)
                        for side in ('left','right')if side in offer['sources']}))
            elif channel=='body':
                # One successful body submission restores the opportunity,
                # even if its result later refuses or misses exact activation.
                self._arm_coverage_priority_used=False
            if pending.independent_recovery:self._record(dict(kind='body_independent_arm_recovery',identity=identity,channel=channel,from_identity=recovery_origin,submitted_ns=now_ns,sources=pending.sources,source_deadlines=pending.deadlines))
            if (channel=='park'and self.profile.raw.get('operator_park_policy')=='arms_then_head_torso_v1'and
                    offer['park_stage']!=self._park_stage):
                self._park_stage=offer['park_stage']
                observed=self.last_observation;reference=self.body.state
                self._record(dict(kind='body_park_stage',stage=self._park_stage,identity=identity,now_ns=now_ns,
                    observation_ns=self.last_observation.sample_ns,physics_revision=self.last_observation.revision,
                    operation_generation=self.operations.generation,
                    groups=tuple(offer['targets']),
                    original_observation=dict(sample_ns=observed.sample_ns,revision=observed.revision,
                        qpos=observed.qpos.tolist(),qvel=observed.qvel.tolist(),qacc=observed.qacc.tolist()),
                    original_reference=dict(position=reference.position.tolist(),
                        velocity=reference.velocity.tolist(),acceleration=reference.acceleration.tolist())))
            if channel!='park':
                # An intervening body fallback must not erase the next arm's
                # fair slot. In particular left/body retries cannot repeatedly
                # reset the cursor to left while a healthy right worker waits.
                if (complete and channel=='body'and self._cursor in(0,1)and
                        self.profile.raw.get('body_fallback_coupling_policy')=='independent_arms_v1'and
                        'bilateral'not in offers and ('left','right')[self._cursor]not in offers and
                        ('left','right')[1-self._cursor]in offers):
                    self._cursor=1-self._cursor
                if not(complete and channel=='body'and self._cursor in(0,1)):
                    self._cursor=2 if channel=='bilateral'else(('left','right','body').index(channel)+1)%3
            self._record(dict(kind='body_job_submitted',identity=identity,channel=channel,submitted_ns=now_ns,
                activation_step=snapshot.activation_step,worker_deadline_ns=deadline,source_deadlines=offer['deadlines'],
                sources=offer['sources'],context=pending.context,
                command_values=pending.command_values,
                reference_snapshot_meta=dict(owner_epoch=snapshot.owner_epoch,revisions=snapshot.revisions,
                    submitted_ns=snapshot.submitted_ns,delay_s=snapshot.delay_s,key=snapshot.key,
                    activation_step=snapshot.activation_step)))
            return

    def _command_value(self,group):
        if group=='head':
            return None if self.head.latest is None else(self.head.latest.orientation,self.head.latest.target)
        return self.body_inputs.controls

    @staticmethod
    def _same_command_value(group,original,current):
        if group!='head':return original==current
        # Keep raw orientations in diagnostics. Admission compares the actual
        # clamped neck target: distinct orientations can map to the same pose.
        if any(type(x)is not tuple or len(x)!=2 for x in(original,current)):return False
        for value in(original,current):
            if (type(value[0])is not tuple or len(value[0])!=4 or
                    type(value[1])is not tuple or len(value[1])!=2 or
                    any(type(v)not in(int,float)or not math.isfinite(v)for row in value for v in row)):
                return False
        return all(abs(a-b)<=HEAD_COMMAND_ROUNDOFF_RAD for a,b in zip(original[1],current[1]))

    def _source_admission(self,pending,now_ns):
        s=self.supervisor
        pending.unchanged_source_lags=()
        pending.head_source_lag_ns=None
        if pending.context!=self._context()or now_ns>=pending.cutoff_ns:return False
        arms=(tuple(zip(pending.intents,pending.token.members))if pending.channel=='bilateral'else
            ((pending.intent,pending.token),)if pending.channel in('left','right')else())
        for intent,token in arms:
            if not s.precheck_candidate(intent.channel,intent.stamp,intent.sequence,
                intent.source.earliest_ns+INPUT_LIFETIME_NS,pending.cutoff_ns,s.coupled_revision,now_ns,submitted=token):return False
        if arms and len(pending.sources)==len(arms):return True
        if pending.channel=='park':return(self.operations.parking and self.operations.operation.deadline_ns>now_ns and
            self._park_eligible(now_ns))
        if (not s.connected or not s.operator_enabled or not s.calibrated or s.stop_latched or
                not s.healthy or not s.focused or not s.clock_valid or
                any(s._feedback_reason(n,now_ns)for n in s.channels)or s._video_reason(s.presentation,now_ns)):
            return False
        velocity=self._body_intent(now_ns)
        unchanged=[];head_lag=None
        for group,source in pending.sources.items():
            if group in ('left','right'):continue
            if group=='head':
                if not self.head.available(self.head.latest,now_ns):return False
                latest=self.head.latest.source
            else:
                if group=='steering'and not velocity.base_active or group=='torso'and not velocity.torso_active:return False
                latest=velocity.source
            if (latest is None or not source.valid(now_ns,s.source_clock_epoch)or
                    now_ns>=pending.deadlines[group]or
                    latest.original<source.original or s._execution_video_reason(pending.frames[group],now_ns)):
                return False
            lag=s._submitted_source_lag_ns(latest,source)
            limit=(self.profile.raw.get('neck_following',{}).get('max_submitted_source_lag_ns',40_000_000)
                if group=='head'else 40_000_000)
            if lag>limit:
                # A later identical command cannot extend the original plan's
                # deadline. Changed commands still use the strict40ms bound.
                if self.profile.raw.get('unchanged_body_command_policy')!='original_200ms_v1':return False
                original=dict(pending.command_values).get(group)
                if(original is None or not self._same_command_value(group,original,self._command_value(group))or lag>=INPUT_LIFETIME_NS):return False
                unchanged.append((group,lag))
            elif group=='head'and lag>40_000_000:head_lag=lag
        pending.unchanged_source_lags=tuple(unchanged)
        pending.head_source_lag_ns=head_lag
        return True

    def _abort_park_execution(self,reason,now_ns):
        if not self.operations.abort(reason,now_ns):return False
        self.body.brake();self.wheels.brake()
        self._record(dict(kind='body_operation_ended',phase=self.operations.phase,reason=self.operations.reason,
            now_ns=now_ns,operation=self.operations.operation,support_enabled=self.plant.support_enabled))
        return True

    def _retry_park_deadline(self,pending,result,now_ns):
        if(self.profile.raw.get('park_deadline_retry_policy')!='two_attempts_original_20s_v1'or
                self._park_retries>=2 or result.error!='expired_during_work'or
                result.deadline_ns!=pending.worker_deadline_ns or result.started_ns<pending.submitted_ns or
                result.finished_ns<result.started_ns or result.finished_ns<pending.worker_deadline_ns or
                not self._source_admission(pending,now_ns)):return False
        self._park_retries+=1
        self.body.brake();self.wheels.brake()
        self._record(dict(kind='body_park_deadline_retry',identity=pending.identity,now_ns=now_ns,
            retry=self._park_retries,operation=self.operations.operation,
            worker_started_ns=result.started_ns,worker_finished_ns=result.finished_ns,
            worker_deadline_ns=pending.worker_deadline_ns,error=result.error))
        self._retire('park_worker_deadline_retry')
        return True

    def _fresh_head_opportunity(self,pending,result,now_ns,*,reference_changed=False,worker_expired=False):
        if (self.profile.raw.get('body_curve_search_policy')!='arm_two_cycle_head_full_body_full_v1'or
                pending.channel!='body'or set(pending.sources)!={'head'}or pending.fresh_head_retry or
                pending.context!=self._context()or now_ns>=min(pending.cutoff_ns,pending.deadlines['head'])or
                result.deadline_ns!=pending.worker_deadline_ns or
                not pending.submitted_ns<=result.started_ns<=result.finished_ns<=now_ns):return None
        if worker_expired:
            # Only a received, completed expiry may request new work. Unknown
            # or still-running outcomes never gain another queued job.
            if result.error!='expired_during_work'or result.finished_ns<pending.worker_deadline_ns:return None
        elif (result.error is not None or result.finished_ns>=pending.worker_deadline_ns or
                type(result.payload)is not dict or result.payload.get('accepted')is not True):return None
        latest=self.head.latest;source=pending.sources['head'];s=self.supervisor
        if (not self.head.available(latest,now_ns)or not source.valid(now_ns,s.source_clock_epoch)or
                s._execution_video_reason(pending.frames['head'],now_ns)or
                worker_expired and latest.source.original<=source.original or
                not(reference_changed or worker_expired)and s._submitted_source_lag_ns(latest.source,source)<=
                    self.profile.raw['neck_following']['max_submitted_source_lag_ns']):return None
        # A reference-context refusal retires the old plan irrevocably. Its
        # one scheduling opportunity can survive that plan's cutoff, but never
        # the original head-source expiry; a new job proves current references.
        expiry=pending.deadlines['head']if reference_changed else min(pending.cutoff_ns,pending.deadlines['head'])
        return (pending.context,pending.identity,expiry,source.original,pending.cutoff_ns)if reference_changed else (pending.context,pending.identity,expiry)

    def _admit(self,result,now_ns):
        pending=self.pending
        if pending is None or result.identity!=pending.identity:return False
        if (result.error is not None or result.deadline_ns!=pending.worker_deadline_ns or
                result.started_ns<pending.submitted_ns or result.finished_ns>=pending.worker_deadline_ns or
                not self._source_admission(pending,now_ns)):
            self.stats['rejections']+=1
            if pending.channel=='park':
                if self._retry_park_deadline(pending,result,now_ns):return False
                self._abort_park_execution('park_worker_failed_or_expired',now_ns)
            retry_pair=bool(self.profile.raw.get('body_ordinary_coupling_policy')in('independent_head_fair_v1','optional_head_complete_batch_v1')and
                pending.channel=='bilateral'and result.error is None and result.deadline_ns==pending.worker_deadline_ns and
                result.started_ns>=pending.submitted_ns and result.finished_ns<pending.worker_deadline_ns and
                type(result.payload)is dict and result.payload.get('accepted')is True)
            head_retry=self._fresh_head_opportunity(pending,result,now_ns,
                worker_expired=result.error=='expired_during_work')
            self._retire('result_time_or_authority')
            self._head_retry=head_retry
            if retry_pair:self._bilateral_cooldown=0
            elif self.profile.raw.get('body_ordinary_coupling_policy')in('independent_head_fair_v1','optional_head_complete_batch_v1')and pending.channel=='bilateral':self._arm_recovery=None
            return False
        payload=result.payload
        if type(payload)is not dict or payload.get('accepted')is not True:
            self.stats['rejections']+=1
            if pending.channel=='park':self._abort_park_execution('complete_park_segment_rejected',now_ns)
            self._retire('worker_refused');return False
        proof_variant='primary'
        if payload.get('head_plans')is not None:
            if pending.optional_head is None:
                self.stats['rejections']+=1;self._retire('worker_refused');return False
            head=pending.optional_head
            alternative=replace(pending,deadlines={**pending.deadlines,'head':head['deadlines']},
                sources={**pending.sources,'head':head['sources']},frames={**pending.frames,'head':head['frames']},
                command_values=(*pending.command_values,('head',head['command_value'])))
            if self._source_admission(alternative,now_ns):
                pending=alternative;self.pending=pending;proof_variant='head_inclusive'
        try:
            plans=payload['head_plans']if proof_variant=='head_inclusive'else payload['plans']
            if type(plans)is not tuple or {p.group for p in plans}!=set(pending.deadlines):raise ValueError('result_group_identity')
            certificate=plans[0].certificate
            if not self.validator.drift_valid(certificate,self.last_observation.qpos,self.body.state.position):raise ValueError('measured_body_or_root_drift')
            prepared=self.body.prepare_many(plans,pending.snapshot,now_ns,pending.deadlines)
            if prepared is None:raise ValueError('body_reference_admission:'+str(self.body.last_rejection))
            wheel=payload.get('wheels');prepared_wheels=None
            if 'steering'in pending.sources and wheel is None:raise ValueError('missing_submitted_wheel_reference')
            if wheel is not None:
                if 'steering'not in pending.sources:raise ValueError('unsolicited_wheel_reference')
                prepared_wheels=self.wheels.prepare(wheel,pending.wheel_snapshot,now_ns,pending.deadlines['steering'])
                if prepared_wheels is None:raise ValueError('wheel_reference_admission')
            if pending.channel in ('left','right','bilateral'):
                intents=pending.intents if pending.channel=='bilateral'else(pending.intent,)
                candidates=[];accelerations=[];origin=plans[0].complete_body.sample(0.)
                for intent in intents:
                    ix=INDICES[intent.channel]
                    candidates.append(Candidate(intent.channel,intent.stamp,intent.sequence,
                    intent.source.earliest_ns+INPUT_LIFETIME_NS,pending.cutoff_ns,
                    tuple(origin.position[ix]),tuple(origin.velocity[ix]),tuple(origin.acceleration[ix]),
                    tuple(self.body_profile.tracking_error[ix]),tuple(self.body_profile.array('velocity')[ix]),
                    tuple(self.body_profile.array('acceleration')[ix]),self.supervisor.coupled_revision))
                    accelerations.append(tuple(self.last_observation.arm_acceleration[ix]))
                accepted=(self.supervisor.commit_batch(tuple(candidates),now_ns,measured_accelerations=tuple(accelerations),
                    path_and_brake_validated=True,submitted=pending.token)if pending.channel=='bilateral'else
                    self.supervisor.commit(candidates[0],now_ns,measured_acceleration=accelerations[0],
                        path_and_brake_validated=True,submitted=pending.token))
                if not accepted:raise ValueError('arm_authority_admission')
            # All checked graphs and authority are ready; no intervening callback
            # can run between the sole owner's preparations and adoptions.
            self.body.adopt(prepared)
            if prepared_wheels is not None:self.wheels.adopt(prepared_wheels)
            self.certificate=certificate;self.last_commit_identity=pending.identity;self.stats['commits']+=1
            for group,source in pending.sources.items():self.committed_sources[group]=source
            if self.configuration.scheduling_policy in('arm_body_batch_v1','end_cycle_arm_body_batch_v1','end_cycle_complete_batch_v1'):self._body_fallback=pending.independent_recovery
            if pending.channel=='park':
                for plan in plans:self.committed_sources[plan.group]=None
            if pending.channel=='bilateral':
                for intent in pending.intents:self.stats['arm_commits'][intent.channel]+=1
            elif pending.channel in ('left','right'):self.stats['arm_commits'][pending.channel]+=1
            self._record(dict(kind='body_commit',identity=pending.identity,channel=pending.channel,now_ns=now_ns,
                sources=pending.sources,source_deadlines=pending.deadlines,worker_started_ns=result.started_ns,
                unchanged_source_lags=pending.unchanged_source_lags,command_values=pending.command_values,
                head_source_lag_ns=pending.head_source_lag_ns,proof_variant=proof_variant,
                worker_finished_ns=result.finished_ns,certificate=certificate,rate_estimate=payload.get('rate_estimate')))
            self._retire('admitted');return True
        except (ValueError,TypeError,KeyError,AttributeError)as error:
            self.stats['rejections']+=1;self._record(dict(kind='body_admission_rejected',reason=str(error),identity=pending.identity,
                channel=pending.channel,now_ns=now_ns,current_step=self.body._step_index,
                expected_step=pending.snapshot.activation_step,current_revisions=tuple(self.body._revisions.items()),
                submitted_revisions=pending.snapshot.revisions))
            if pending.channel=='park':self._abort_park_execution('park_execution_admission_rejected',now_ns)
            retry_pair=bool(self.profile.raw.get('body_ordinary_coupling_policy')in('independent_head_fair_v1','optional_head_complete_batch_v1')and
                pending.channel=='bilateral'and str(error)=='body_reference_admission:activation_reference_context')
            head_retry=(self._fresh_head_opportunity(pending,result,now_ns,reference_changed=True)
                if str(error)=='body_reference_admission:activation_reference_context'else None)
            self._retire('admission_rejected')
            self._head_retry=head_retry
            if retry_pair:self._bilateral_cooldown=0
            elif self.profile.raw.get('body_ordinary_coupling_policy')in('independent_head_fair_v1','optional_head_complete_batch_v1')and pending.channel=='bilateral':self._arm_recovery=None
            return False

    def _poll(self,now_ns):
        due=self.pending is not None and self.pending.snapshot.activation_step<=self.body._step_index
        identity=None if self.pending is None else self.pending.identity;found=False
        for name,worker in self.workers.items():
            result=worker.poll_deferred()
            if result is None:continue
            if self._late_workers.get(name)==result.identity:
                del self._late_workers[name]
                self._record(dict(kind='body_worker_result_collected',worker=name,
                    identity=result.identity,observed_ns=time.monotonic_ns()))
            if self.pending is None or result.identity!=self.pending.identity:continue
            if self.pending.deferred_result is None:self.pending.deferred_result=result
        if self.pending is not None and self.pending.snapshot.activation_step==self.body._step_index:
            result=self.pending.deferred_result
            if result is not None:
                found=True
                self._admit(result.materialize(),now_ns)
        if due:self._record(dict(kind='body_poll',identity=identity,now_ns=now_ns,result_ready=found,
            current_step=self.body._step_index))
        if self.pending is not None and (self.body._step_index>self.pending.snapshot.activation_step or now_ns>=self.pending.cutoff_ns):
            self.stats['late']+=1
            if self.pending.channel=='park':self._abort_park_execution('park_execution_deadline',now_ns)
            self._retire('activation_missed')

    def _motor_off_passive(self):
        return bool(self.profile.raw.get('motor_off_timing_policy')=='motor_off_passive_100ms_v1'and
            not self.plant.support_enabled and not self.supervisor.operator_enabled and
            self.operations.phase in ('disabled','parked_disabled')and
            self.body.at_rest and self.wheels.at_rest and
            not np.any(self.last_observation.actuator_force))

    def step(self,now_ns=None,*,owner_started_ns=None,control_ingress=None,health_ingress=None):
        if self.closed:raise RuntimeError('body_runtime_closed')
        began=time.monotonic_ns();explicit=now_ns is not None
        arm_commits_before=sum(self.stats['arm_commits'].values())
        if control_ingress is not None and(not callable(control_ingress)or explicit):
            raise ValueError('realtime_owner_control_ingress_required')
        if health_ingress is not None and(not callable(health_ingress)or explicit):
            raise ValueError('realtime_owner_health_ingress_required')
        if owner_started_ns is not None and (explicit or type(owner_started_ns)is not int or not 0<=owner_started_ns<=began):
            raise ValueError('valid_body_owner_cycle_start_required')
        owner=began if owner_started_ns is None else owner_started_ns
        cpu_began=time.thread_time_ns();stages={};last_mark=began
        def mark(name):
            nonlocal last_mark
            instant=time.monotonic_ns();stages[name]=stages.get(name,0)+instant-last_mark;last_mark=instant
        now=began if now_ns is None else now_ns
        from .timing_policy import body_owner_budgets
        active_work_budget,active_start_gap=body_owner_budgets(self.profile.raw)
        if type(now)is not int or now<self.supervisor._last_now_ns:raise ValueError('monotonic_body_owner_clock_required')
        gap=None if self._last_owner_start is None else (now if explicit else owner)-self._last_owner_start
        self._last_owner_start=now if explicit else owner
        if gap is not None:
            self.stats['max_start_gap_ns']=max(self.stats['max_start_gap_ns'],gap)
            gap_budget=100_000_000 if self.last_cycle_motor_off_passive else active_start_gap
            if gap>gap_budget:self.external_fault('body_owner_start_gap',now,dict(gap_ns=gap,budget_ns=gap_budget))
        motor_off_passive=self._motor_off_passive()
        self._observe(self.plant.observe(now));mark('observe')
        self._refresh_disabled_hold(now);mark('disabled_hold_proof')
        if (self.pending is not None and
                self.profile.raw.get('body_auxiliary_submission_policy')in('completed_boundary_pipeline_v1','completed_boundary_head_pipeline_v1')and
                self.pending.channel=='body'and self.pending.snapshot.delay_s==0. and
                self.pending.snapshot.activation_step==self.body._step_index):
            if control_ingress is not None:
                control_ingress(time.monotonic_ns())
                now=time.monotonic_ns()
                mark('completed_boundary_current_control_ingress')
            # Wall time may expire an unchanged member while physics stays at
            # this boundary. Retire its captured proof before any adoption.
            expired=tuple(name for name in GROUPS if self.body.mode(name)=='pursuit'and now>=self.body.deadline(name))
            wheel_expired=self.wheels.reference.mode=='pursuit'and now>=self.wheels.reference.deadline_ns
            if expired or wheel_expired:
                for name in expired:self.body.brake(name)
                if wheel_expired:self.wheels.brake()
                self._retire('activation_reference_expired')
        self._enforce(now);mark('authority')
        self._poll(now);mark('worker_poll_and_admission')
        self._enforce(now);mark('authority')
        self._schedule(now);mark('planning_submit')
        reference_start=now
        if (self.configuration.scheduling_policy=='end_cycle_complete_batch_v1'and
                self.profile.raw.get('candidate_idle_poll_policy')=='nonblocking_same_activation_v2'and
                self.pending is not None and self.pending.channel!='park'and
                self.pending.snapshot.activation_step==self.body._step_index):
            # One last nonblocking read before the first irreversible quantum.
            # Once physics advances this snapshot cannot ever be adopted; do
            # not let that dead pending job consume the next whole owner slot.
            boundary=now if explicit else time.monotonic_ns()
            self._enforce(boundary);self._poll(boundary)
            if self.pending is not None and self.pending.snapshot.activation_step==self.body._step_index:
                self.stats['late']+=1
                self._retire('activation_missed')
            self._enforce(boundary);self._schedule(boundary)
            # Resubmission predicts expiry from this later original instant.
            # Share its conservative projection; real wall expiry still wins.
            reference_start=boundary
            mark('pre_advance_retirement_and_resubmit')
        for i in range(self.physics_steps):
            if health_ingress is not None:
                health_ingress(time.monotonic_ns())
                mark('health_ingress')
            actuation=now+i*2_000_000 if explicit else time.monotonic_ns()
            self._enforce(actuation)
            if i and self.pending is None and self._head_retry is not None:
                # Only a genuinely newer head after an exact reference refusal
                # can use the remaining nonzero quanta to THIS cycle's final
                # boundary. Full proof/admission and the one-period worker cap
                # remain; never wait or forecast zero additional physics.
                self._schedule(actuation,head_retry_steps=self.physics_steps-i)
                mark('fresh_head_midcycle_submit')
                if not explicit:
                    # Preparing/enqueueing may cross an original expiry. No
                    # following interval may use the pre-offer wall instant.
                    actuation=time.monotonic_ns()
                    self._enforce(actuation)
            motor_off_passive=motor_off_passive and self._motor_off_passive()
            work_budget=100_000_000 if motor_off_passive else active_work_budget
            if not explicit and actuation-owner>work_budget:self.external_fault('body_owner_overrun',actuation)
            mark('authority')
            boundary=max(actuation+2_000_000,reference_start+(i+1)*2_000_000)
            # Motor evidence must cover the complete authorized interval,
            # including its END control. Check the future bound without
            # advancing the supervisor's real monotonic decision clock.
            feedback_reasons=tuple(self.supervisor._feedback_reason(side,boundary)for side in('left','right'))
            if any(feedback_reasons):
                pursuing=any(self.body.mode(name)=='pursuit'for name in GROUPS)or self.wheels.reference.mode=='pursuit'
                self.body.brake();self.wheels.brake()
                if pursuing:self._record(dict(kind='body_feedback_interval_brake',now_ns=actuation,
                    boundary_ns=boundary,reasons=feedback_reasons,
                    original_feedback_times={side:(None if self.supervisor.channels[side].observation is None else
                        self.supervisor.channels[side].observation.field_times)for side in('left','right')}))
            start,wstart=self.body.state,self.wheels.state
            end=self.body.advance(actuation,boundary_ns=boundary)
            wend=self.wheels.advance(actuation,boundary_ns=boundary)
            mark('reference')
            measured=self.plant.advance_interval(start,end,wstart,wend)if self.plant.support_enabled else self.plant.step()
            if explicit:measured=self.plant._body_observation(self.plant.observe(now+(i+1)*2_000_000))
            self._observe_substep(measured.original,final=i==self.physics_steps-1)
            motor_off_passive=motor_off_passive and not measured.support_enabled and not np.any(measured.original.actuator_force)
            mark('physics_and_observation')
            checked=self.guard.check(measured,end,wend)
            if not checked.accepted:self.external_fault('body_measured_constraints',measured.original.sample_ns,dict(reasons=checked.reasons,values=checked.values))
            if not self.validator.drift_valid(self.certificate,measured.original.qpos,end.position):
                self.external_fault('body_scene_or_tracking_drift',measured.original.sample_ns)
            self._update_measured_rest(measured,checked.accepted)
            park_was_active=self.operations.parking
            self.operations.update(measured.original.sample_ns,eligible=bool(self._park_eligible(measured.original.sample_ns)),
                continuity=self._continuity(),references_at_rest=self.body.at_rest and self.wheels.at_rest)
            if park_was_active and not self.operations.parking:self._record(dict(kind='body_operation_ended',phase=self.operations.phase,
                reason=self.operations.reason,now_ns=measured.original.sample_ns,operation=self.operations.operation,
                support_enabled=self.plant.support_enabled))
            mark('measured_and_scene_guards')
            if self.substep_sink is not None:self.substep_sink(measured,end,wend,self)
            self.stats['substeps']+=1
            mark('substep_recording')
        if (self.configuration.scheduling_policy in('end_cycle_serialized_v1','end_cycle_arm_body_batch_v1','end_cycle_bilateral_v1','end_cycle_complete_batch_v1')and
                self.pending is not None and self.pending.channel!='park'and
                self.pending.snapshot.activation_step==self.body._step_index):
            # All declared physics steps have reached the EXACT forecast
            # activation state. Use the otherwise idle owner tail to admit a
            # ready result before the next input batch supersedes its source.
            # Never wait for a worker or move the forecast to another step.
            if control_ingress is not None:
                control_ingress(time.monotonic_ns())
                mark('end_cycle_control_ingress')
            if self.configuration.scheduling_policy=='end_cycle_complete_batch_v1':
                # Exact activation physics is complete. A ready result needs
                # no artificial wait; the ordinary slot remains one bounded
                # fallback attempt when this first nonblocking read is empty.
                boundary=self.last_observation.sample_ns if explicit else time.monotonic_ns()
                self._enforce(boundary);self._poll(boundary)
                mark('ready_result_admission')
            if (self.pending is not None and not explicit and
                    self.profile.raw.get('candidate_idle_poll_policy')!='nonblocking_same_activation_v2'):
                offset=round(self.profile.raw['candidate_commit_offset_s']*1e9)
                interval=(self.profile.raw['candidate_idle_poll_interval_ns']
                    if self.profile.raw.get('candidate_idle_poll_policy')=='bounded_same_activation_v1'else None)
                # Sleep only inside the old idle allowance. Recheck the same
                # immutable activation state without adding physics, renewing
                # deadlines or busy-waiting. Attempts are independently finite.
                attempts=1 if interval is None else math.ceil(offset/interval)+1
                for _ in range(attempts):
                    remaining=owner+offset-time.monotonic_ns()
                    if remaining<=0:break
                    time.sleep((remaining if interval is None else min(remaining,interval))/1e9)
                    if interval is not None:
                        boundary=time.monotonic_ns()
                        self._enforce(boundary);self._poll(boundary)
                        mark('idle_ready_admission')
                        if self.pending is None:break
            if self.pending is not None:
                boundary=self.last_observation.sample_ns if explicit else time.monotonic_ns()
                self._enforce(boundary);self._poll(boundary)
                mark('end_cycle_admission')
        if (self.profile.raw.get('body_auxiliary_submission_policy')in('completed_boundary_pipeline_v1','completed_boundary_head_pipeline_v1')and
                self.pending is None and not self.operations.parking and
                sum(self.stats['arm_commits'].values())>arm_commits_before):
            # Submit one body-only proof into natural inter-cycle time. Never
            # wait, advance physics, or submit beside an existing arm job.
            # Next cycle ingests current controls BEFORE _poll; an unfinished
            # zero-lead job retires before its first irreversible quantum.
            boundary=self.last_observation.sample_ns if explicit else time.monotonic_ns()
            self._enforce(boundary);self._schedule(boundary,auxiliary_only=True)
            mark('completed_boundary_auxiliary_submit')
        self.tick_index+=1
        self.last_cycle_motor_off_passive=bool(motor_off_passive and self._motor_off_passive())
        elapsed=time.monotonic_ns()-owner
        self._record(dict(kind='body_cycle',tick=self.tick_index,owner_started_ns=owner,owner_elapsed_ns=elapsed,
            explicit_virtual_clock=explicit,observation_ns=self.last_observation.sample_ns,revision=self.plant.revision,
            owner_prelude_ns=began-owner,thread_cpu_ns=time.thread_time_ns()-cpu_began,stages_wall_ns=dict(stages),
            measurement_end='before_diagnostic_offer',operation=self.operations.phase,operation_reason=self.operations.reason,label=self.status_label,
            motor_off_passive=self.last_cycle_motor_off_passive,
            base_phase=self.base.phase,
            measured_rest_since_ns=self.measured_rest_since_ns,
            measured_rest_since_simulation_s=self.measured_rest_since_simulation_s,
            modes={n:self.body.mode(n)for n in GROUPS}))
        mark('diagnostics')
        for name,value in stages.items():self.stats['stage_max_wall_ns'][name]=max(self.stats['stage_max_wall_ns'].get(name,0),value)
        elapsed=time.monotonic_ns()-owner;self.stats['max_owner_ns']=max(self.stats['max_owner_ns'],elapsed)
        work_budget=100_000_000 if self.last_cycle_motor_off_passive else active_work_budget
        if not explicit and elapsed>work_budget:self.external_fault('body_owner_overrun',time.monotonic_ns(),dict(elapsed_ns=elapsed,budget_ns=work_budget))
        return self.last_observation

    def close(self):
        if self.closed:return
        self._retire('owner_close')
        for worker in self.workers.values():worker.close()
        self.workers.clear();self.closed=True

    def __enter__(self):return self
    def __exit__(self,*_):self.close()


def create_body_runtime(configuration,*,motion_guard=None,**kwargs):
    """Explicit launch selection; guard pin is separate from configuration identity."""
    if any(k in kwargs for k in("region_guard","guard_context","guard_artifact_sha256")):
        raise ValueError("test_guard_injection_not_launchable")
    if configuration.motion_policy=="guarded_targets_v1":
        from .simple_body_runtime import SimpleBodyRuntime
        return SimpleBodyRuntime(configuration,motion_guard=motion_guard,**kwargs)
    if motion_guard is not None:raise ValueError("unexpected_guard_for_legacy_motion")
    return BodyRuntime(configuration,**kwargs)
