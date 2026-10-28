"""Timestamped two-axis head following under the arm owner's shared Stop.

Optimization and full brake/geometry proof run in one owned worker. Runtime
hooks only fence proposals, advance immutable references and inspect measured
plant values. Global head/static and arm/head obligations are disjoint.
"""
from dataclasses import replace
import math,pickle,time
import numpy as np
from .mapping import quaternion_matrix
from .model import RobotModel,SimulationProfile
from .motion import MotionGenerator,JointState,BrakeTrajectory,ReferenceExecutor
from .planner import CollisionValidator
from .workers import LatestWorker,Job
from .shared_slot import LatestSharedSlot

def gaze(q):
    forward=quaternion_matrix(q)@np.array([0.,0.,-1.]);horizontal=math.hypot(forward[0],forward[2])
    return math.atan2(-forward[0],-forward[2]),math.atan2(forward[1],horizontal),horizontal

def initial_heading(q):
    yaw,_,horizontal=gaze(q)
    if horizontal>=.05:return yaw
    right=quaternion_matrix(q)[:,0]
    return math.atan2(-right[2],right[0])

def planning_factory(profile_path,initial_qpos,startup_receipt,preflight_reference=None):
    from .runtime import context_state
    model=RobotModel(profile=SimulationProfile.load(profile_path));geometry=CollisionValidator(model).neck_geometry
    preflight_started=time.monotonic_ns()
    if model.profile.raw.get('neck_preflight_policy')is not None:
        from .neck_preflight import load
        envelope=load(geometry,initial_qpos,preflight_reference)
    else:
        if preflight_reference is not None:raise ValueError('declared_static_preflight_policy_required')
        envelope=geometry.prepare_static_envelope(initial_qpos,time.monotonic_ns()+12_000_000_000)
    envelope['startup_preflight_elapsed_ns']=time.monotonic_ns()-preflight_started
    if not envelope['accepted']:raise RuntimeError('neck_static_envelope_startup_rejected')
    # This exact owned worker publishes its completed static proof before
    # ready. The parent adopts the SAME origin and box, avoiding duplicate
    # multi-second computation on the startup critical path.
    startup_receipt.put_nowait(dict(envelope=envelope,origin=np.array(initial_qpos,copy=True)))
    startup_receipt.close()
    validator=geometry.validator();profile=geometry.policy.profile;generator=MotionGenerator(profile)
    def compute(job):
        origin=context_state(job['context'],job['delay_s'],job['submitted_ns'],profile)
        proposal=generator.propose(origin,job['target'])
        if proposal is None:return dict(accepted=False,reason='neck_generation')
        own=proposal.export().slice(0.,min(proposal.duration,job['horizon_s']))
        complete=own.then(BrakeTrajectory(own.sample(own.duration),profile).export())
        certificate=validator.validate_scheduled(complete,job['qpos'],deadline_ns=job['deadline_ns'])
        return dict(accepted=certificate.accepted,reason=certificate.reason,certificate=certificate,
                    origin=origin,path=own,path_bytes=pickle.dumps(own,protocol=5))
    return compute

class HeadCoordinator:
    def __init__(self,runtime,archive_dir=None,*,archive_options=None,preflight_reference=None):
        self.runtime=runtime;self.geometry=runtime.validator.neck_geometry;self.profile=self.geometry.policy.profile
        initial=runtime.plant.observe().qpos;self.preflight=None
        self.reference=ReferenceExecutor(initial[self.geometry.qids],self.profile);self.path_bytes=None
        self.latest=self.anchor=self.fence=self.pending=self.committed=None;self.last_submitted=-1;self.serial=0
        self.anchor_context=None;self.mapping_policy='gravity_pitch_yaw_reference_v2'
        self.stats=dict(inputs=0,commits=0,rejected=0,stale=0,drift=0,jobs=0,brakes=0,worker_failures=0)
        self.measured_peak=dict(velocity=0.,acceleration=0.,jerk=0.,effort=0.,tracking=0.);self.previous_acceleration=None;self.closed=False
        from .runtime import measured_summary
        self.measured_summary=measured_summary
        self.guard_limits={name:tuple((self.profile.values(field)+1e-8).tolist())for name,field in [('velocity','velocity_rad_s'),('acceleration','acceleration_rad_s2'),('jerk','jerk_rad_s3'),('effort','effort_nm')]}
        self.guard_limits['tracking']=(self.profile.raw['tracking_error_rad']+1e-8,)*2
        self.lower,self.upper=self.profile.lower.tolist(),self.profile.upper.tolist()
        startup=LatestSharedSlot(65536)
        self.worker=None
        try:
            self.worker=LatestWorker(planning_factory,runtime.profile_path,initial,startup,preflight_reference,name='teleop-v2-head-plan',archive_dir=archive_dir,archive_options=archive_options)
            if not self.worker.ready.wait(15):raise TimeoutError('neck_static_preflight_15s')
            value=startup.get_nowait();proof=value['envelope']
            if (proof['accepted']is not True or proof['model']!=runtime.model.identity or
                not math.isfinite(proof['margin_m'])or proof['margin_m']<0 or
                not np.array_equal(value['origin'],initial)or
                not np.array_equal(proof['centre'],self.geometry.policy.centre)or
                not np.array_equal(proof['radius'],self.geometry.policy.radius)):
                raise ValueError('neck_static_preflight_receipt_mismatch')
            origin=initial.copy();origin.flags.writeable=False
            self.geometry.static_envelope=(origin,proof['margin_m']);self.preflight=proof
        except BaseException:
            if self.worker is not None:self.worker.close()
            raise
        finally:startup.close()
        runtime.plant.configure_neck(self.geometry)
        runtime.supervisor.auxiliary_rest_check=self.at_rest
        runtime.supervisor.auxiliary_motion_mode=lambda:self.reference.mode
    def at_rest(self,now_ns):
        observed=self.runtime.last_observation
        return bool(self.reference.mode=='hold'and observed is not None and 0<=now_ns-observed.sample_ns<=250_000_000 and
            np.all(abs(observed.qvel[self.geometry.dofs])<=self.profile.raw['stationary_velocity_rad_s'])and
            np.all(abs(observed.qacc[self.geometry.dofs])<=self.profile.raw['stationary_acceleration_rad_s2']))
    def stamp(self):return replace(self.runtime.supervisor.stamp('left'),grab_generation=0)
    def matches_stamp(self,stamp):
        s=self.runtime.supervisor
        return (stamp.session_epoch==s.session_epoch and stamp.grab_generation==0 and
            stamp.stop_generation==s.stop_generation and stamp.config_hash==s.config_hash and
            stamp.model_hash==s.model_hash and stamp.scene_revision==s.scene_revision and
            stamp.calibration_revision==s.calibration_revision)
    def accept(self,action,source,frame,now_ns):
        s=self.runtime.supervisor
        if action.stamp!=self.stamp()or not source.valid(now_ns,s.source_clock_epoch)or source.upper_age(now_ns)>=200_000_000:return False
        yaw,pitch,horizontal=gaze(action.head_orientation)
        if self.fence!=action.stamp:
            self.brake('calibration_revision');self.latest=None;self.pending=None;self.fence=action.stamp
            # X is display-only and changes no robot stamp. A Stop fence also
            # does not redefine the physical heading. New session/alignment
            # admission establishes yaw, while pitch always retains gravity.
            context=(action.stamp.session_epoch,action.stamp.config_hash,action.stamp.model_hash,
                action.stamp.scene_revision,action.stamp.calibration_revision)
            if self.anchor is None or self.anchor_context!=context:
                self.anchor=(initial_heading(action.head_orientation),0.,self.runtime.last_observation.qpos[self.geometry.qids].copy())
                self.anchor_context=context
        if self.latest is not None and source.original<=self.latest['source'].original:return False
        a,b,q=self.anchor;previous=self.latest['target'][0]if self.latest else q[0]
        target=np.array([q[0]+math.atan2(math.sin(yaw-a),math.cos(yaw-a))if horizontal>=.05 else previous,-pitch])
        target=np.maximum(self.profile.lower+self.profile.tracking_error,np.minimum(self.profile.upper-self.profile.tracking_error,target))
        self.latest=dict(source=source,frame=frame,stamp=action.stamp,target=target,orientation=tuple(action.head_orientation));self.stats['inputs']+=1
        return True
    def available(self,sample,now_ns):
        s=self.runtime.supervisor;o=self.runtime.last_observation
        return (sample is not None and self.matches_stamp(sample['stamp'])and s.operator_enabled and s.connected and s.calibrated and s.healthy and s.focused and s.clock_valid and not s.stop_latched
            and sample['source'].valid(now_ns,s.source_clock_epoch)and sample['source'].upper_age(now_ns)<200_000_000
            and o is not None and 0<=now_ns-o.sample_ns<=250_000_000 and s._video_reason(sample['frame'],now_ns)is None)
    def brake(self,reason):
        if self.reference.mode=='pursuit':self.reference.brake();self.stats['brakes']+=1
        self.pending=None
    def context(self):
        from .runtime import ReferenceContext
        r=self.reference
        return ReferenceContext(r.mode,r.state,r.elapsed,r.deadline_ns,self.path_bytes if r.mode=='pursuit'else None,r.path.initial if r.mode=='braking'else None,r.pursuit_budget_ns)
    def schedule(self,now_ns,owner_started_ns):
        if not self.available(self.latest,now_ns):self.brake('input_authority');return
        if self.pending is not None:return
        source=self.latest['source']
        if source.original<=self.last_submitted:return
        if self.worker.process.exitcode is not None:
            self.stats['worker_failures']+=1;self.runtime.external_fault('head_planner_died',now_ns);return
        deadline=owner_started_ns+self.runtime.period_ns
        horizon=min(self.profile.raw['max_candidate_s'],(source.earliest_ns+200_000_000-deadline)/1e9)
        if horizon<=0:return
        self.serial+=1;identity='head-'+str(self.serial)
        payload=dict(context=self.context(),delay_s=self.runtime.period_ns/1e9,submitted_ns=now_ns,
            qpos=self.runtime.last_observation.qpos,deadline_ns=deadline,horizon_s=horizon,target=self.latest['target'])
        if self.worker.submit(Job(identity,deadline,payload)):
            self.pending=dict(identity=identity,source_sample=self.latest,deadline_ns=deadline,horizon_s=horizon)
            self.last_submitted=source.original;self.stats['jobs']+=1
    def commit(self,now_ns):
        from .runtime import same_state
        pending=self.pending;result=self.worker.poll()
        if pending is None:return
        if now_ns>=pending['deadline_ns']:
            self.pending=None;self.stats['stale']+=1;return
        if result is None:return
        if result.identity!=pending['identity']:return
        self.pending=None;sample=pending['source_sample']
        lag=math.ceil(max(0,self.latest['source'].original-sample['source'].original)*1_000_000/(1_000_000-(self.runtime.supervisor.source_clock_rate_bound_ppm or 0)))if self.latest else 2**63
        if not self.available(sample,now_ns)or lag>40_000_000:
            self.stats['stale']+=1;return
        value=result.payload
        if result.error is not None or not isinstance(value,dict)or not value.get('accepted'):
            self.stats['rejected']+=1;return
        cert=value['certificate'];obs=self.runtime.last_observation
        if not same_state(self.reference.state,value['origin'])or not self.geometry.validator().drift_valid(cert,obs.qpos,self.reference.state.position):
            self.stats['drift']+=1;return
        deadline=sample['source'].earliest_ns+200_000_000
        self.reference.commit(value['path'],deadline,pursuit_budget_ns=math.floor(pending['horizon_s']*1e9))
        self.path_bytes=value['path_bytes'];self.committed=sample;self.stats['commits']+=1
        self.runtime._record(dict(kind='head_commit',time_ns=now_ns,source_original_ns=sample['source'].original,source_earliest_ns=sample['source'].earliest_ns,deadline_ns=deadline,pursuit_budget_ns=self.reference.pursuit_budget_ns,source_lag_upper_ns=lag,reference=self.reference.state.position.tolist()))
    def advance(self,dt,step_end,now_ns):
        if self.reference.mode=='pursuit'and not self.available(self.committed,now_ns):self.brake('shared_authority')
        return self.reference.advance(dt,step_end)
    def guard(self,observed,now_ns):
        g=self.geometry;q=observed.qpos[g.qids];v=observed.qvel[g.dofs];a=observed.qacc[g.dofs];effort=self.runtime.plant.data.qfrc_actuator[g.dofs]
        fields={'velocity':v,'acceleration':a,'effort':effort,'tracking':q-self.reference.state.position}
        if self.previous_acceleration is not None:fields['jerk']=(a-self.previous_acceleration)/self.runtime.physics_dt
        self.previous_acceleration=a.copy();failed=[]
        peaks,failed=self.measured_summary(fields,q,self.guard_limits,self.lower,self.upper)
        for key,value in peaks.items():self.measured_peak[key]=max(self.measured_peak[key],value)
        if not g.static_scene_contains(observed.qpos):failed.append('static_scene_envelope')
        if failed:self.runtime.external_fault('head_measured_'+','.join(failed),now_ns,dict(position=q.tolist(),velocity=v.tolist(),acceleration=a.tolist(),effort=effort.tolist()));self.brake('measured_guard')
    def close(self):
        if self.closed:return {}
        self.closed=True;return dict(worker=self.worker.close(),stats=self.stats,measured_peak=self.measured_peak,preflight=self.preflight)
