"""Prospective sole MuJoCo actuator adapter, not a runtime capability grant.

Actual source servos, contacts, inertias and passive gravity compensation stay
in place. Base force caps are narrowed to inspected SDK5.5 Nm. Support off zeros
both gain and bias; ctrl=0 on a position servo is not motor disable. No qpos
writes occur here after the inherited declared initial condition.
"""
from dataclasses import asdict,dataclass
import hashlib,json
import mujoco
import numpy as np
import time
from .body_limits import BodyMotionProfile
from .model import RobotModel,finite_vector
from .motion import JointState
from .plant import MujocoPlant,Observation

DRIVES=('BpR','BpL','BpC')
COUPLING_POLICIES=('commanded_joint_inertia_v1','measured_root_wheel_coupling_v1')
TIMING_POLICIES=('held_sample_v1','current_reference_interval_v1','observed_control_interval_v2')


@dataclass(frozen=True)
class BodyObservation:
    original: object
    body: JointState
    wheels: JointState
    body_effort: np.ndarray
    wheel_effort: np.ndarray
    support_enabled: bool


class BodyPlant(MujocoPlant):
    def configure_neck(self,geometry):
        raise RuntimeError('body_reference_already_owns_neck_axes')

    def measured_constraints(self):
        raise RuntimeError('complete_body_wheel_and_root_guard_required')

    def measurement_constraints(self,*args,**kwargs):
        # Inheriting the14-arm helper would silently omit the very axes this
        # adapter adds. There is no qualified complete body guard yet.
        raise RuntimeError('complete_body_wheel_and_root_guard_required')

    def __init__(self,arm_model_profile,limits,initial_qpos,park_position,*,
                 coupling_policy='commanded_joint_inertia_v1',timing_policy='held_sample_v1',
                 wheel_geometry_policy=None,drive_limits=None,
                 end_control_policy='unshaped_v1',root_limits=None,reference_constraint_policy='full_numerical_v1',
                 manifest_path=None):
        from .body_dynamics import WheelLimits,RootLimits
        if (type(limits) is not BodyMotionProfile or coupling_policy not in COUPLING_POLICIES or
                timing_policy not in TIMING_POLICIES or drive_limits is not None and type(drive_limits) is not WheelLimits):
            raise ValueError('explicit_dimensioned_body_actuation_policy_required')
        model=RobotModel(manifest_path=manifest_path,profile=arm_model_profile,wheel_geometry_policy=wheel_geometry_policy);m=model.mj
        self.limits=limits;self.coupling_policy=coupling_policy;self.timing_policy=timing_policy
        if (end_control_policy not in ('unshaped_v1','bounded_wheel_reaction_v1')or
                (end_control_policy=='unshaped_v1')!=(root_limits is None)or
                root_limits is not None and(type(root_limits)is not RootLimits or drive_limits is None or
                    timing_policy!='observed_control_interval_v2')):
            raise ValueError('explicit_observed_wheel_reaction_policy_and_limits_required')
        if reference_constraint_policy not in ('full_numerical_v1','joint_position_velocity_v1'):
            raise ValueError('explicit_reference_constraint_policy_required')
        self.reference_constraint_policy=reference_constraint_policy
        self.drive_limits=drive_limits;self.root_limits=root_limits
        self.end_control_policy=end_control_policy
        self.body_jids=np.array([m.joint(n).id for n in limits.names])
        self.body_qids=m.jnt_qposadr[self.body_jids].copy();self.body_dofs=m.jnt_dofadr[self.body_jids].copy()
        self.body_actuators=np.array([m.actuator(n+'_position').id for n in limits.names])
        self.wheel_jids=np.array([m.joint(n).id for n in DRIVES]);self.wheel_qids=m.jnt_qposadr[self.wheel_jids].copy()
        self.wheel_dofs=m.jnt_dofadr[self.wheel_jids].copy()
        self.wheel_actuators=np.array([m.actuator(n+'_velocity').id for n in DRIVES])
        from .linear_grippers import actuator_ids
        self.gripper_actuators = actuator_ids(m)
        self.gripper_qids = m.jnt_qposadr[m.actuator_trnid[self.gripper_actuators, 0]].copy()
        if set(np.r_[self.body_actuators,self.wheel_actuators,self.gripper_actuators])!=set(range(m.nu)):
            raise ValueError('every_source_actuator_must_be_accounted')
        if not np.array_equal(m.jnt_range[self.body_jids],np.array([(a.source_lower,a.source_upper) for a in limits.axes])):
            raise ValueError('body_source_ranges_changed')
        self.park_position=finite_vector(park_position,20,'declared park endpoint')
        if np.any(self.park_position<limits.lower) or np.any(self.park_position>limits.upper):
            raise ValueError('park_outside_internal_reserve')
        self.park_position.flags.writeable=False
        drive_cap=5.5 if drive_limits is None else drive_limits.effort_nm
        caps=np.r_[limits.array('effort'),[drive_cap]*3];ids=np.r_[self.body_actuators,self.wheel_actuators]
        if (not m.actuator_forcelimited[ids].all() or
                np.any(m.actuator_forcerange[ids,0]>-caps) or np.any(m.actuator_forcerange[ids,1]<caps)):
            raise ValueError('body_caps_may_only_narrow_source_force_ranges')
        m.actuator_forcerange[ids,0]=-caps;m.actuator_forcerange[ids,1]=caps
        compiled=np.empty(mujoco.mj_sizeModel(m),dtype=np.uint8);mujoco.mj_saveModel(m,buffer=compiled)
        policy=dict(schema='prospective-body-actuation-v1',source_identity=model.identity,
            body_limits=limits.identity,compiled_sha256=hashlib.sha256(compiled).hexdigest(),
            coupling=coupling_policy,timing=timing_policy,wheel_geometry=wheel_geometry_policy,
            park_position=self.park_position.tolist(),drive_effort_nm=drive_cap,
            support_off='zero_source_actuator_gain_and_bias_keep_passive_gravcomp')
        if reference_constraint_policy!='full_numerical_v1':policy['reference_constraint_policy']=reference_constraint_policy
        if drive_limits is not None:policy['drive_limits']=drive_limits.identity
        if root_limits is not None:policy.update(end_control_policy=end_control_policy,root_limits=asdict(root_limits))
        if arm_model_profile.raw.get('supported_arm_rest_policy')is not None:
            policy['supported_arm_rest_policy']=arm_model_profile.raw['supported_arm_rest_policy']
        self.actuation_policy=policy
        model.identity=hashlib.sha256(json.dumps(policy,sort_keys=True).encode()).hexdigest()
        super().__init__(model,initial_qpos=initial_qpos)
        self._gains=m.actuator_gainprm.copy();self._bias=m.actuator_biasprm.copy()
        self._kp=self._gains[self.body_actuators,0];self._kv=-self._bias[self.body_actuators,2]
        self._drive_gain=self._gains[self.wheel_actuators,0]
        if np.any(self._kp<=0) or np.any(self._drive_gain<=0):raise ValueError('positive_source_servo_gains_required')
        self._mass=np.empty((m.nv,m.nv));self._desired_v=np.zeros(m.nv);self._desired_a=np.zeros(m.nv)
        self._unactuated=np.r_[np.arange(6),self.wheel_dofs]
        self._coupling_selection=np.ix_(self.body_dofs,self._unactuated)
        self._interval_reference=self._interval_wheels=None
        self._body_hold=self.data.qpos[self.body_qids].copy()
        self._lower=limits.lower;self._upper=limits.upper
        self._rv=limits.reference_velocity;self._ra=limits.reference_acceleration
        self._wheel_rv=10.47 if drive_limits is None else drive_limits.reference_velocity_rad_s
        self._wheel_ra=30. if drive_limits is None else drive_limits.reference_acceleration_rad_s2
        self._rest_v=np.full(20,.002);self._rest_v[16]=.0002
        self._rest_a=np.full(20,.05);self._rest_a[16]=.005
        if arm_model_profile.raw.get('supported_arm_rest_policy')=='acceleration_point2_v1':
            self._rest_a[:14]=.2
        self._reaction_probe=None if root_limits is None else mujoco.MjData(m)
        self.reaction_checks=self.reaction_attempts=self.reaction_applied=self.reaction_rejected=0
        self.support_enabled=False;self._set_support(False)

    def _set_support(self,enabled):
        self.data.ctrl[:]=0
        if enabled:
            self.model.mj.actuator_gainprm[:]=self._gains;self.model.mj.actuator_biasprm[:]=self._bias
            # Install the measured hold BEFORE evaluating restored servos.
            # A ctrl=0 position target would expose a zero-angle acceleration
            # transient to the owner even before any integration occurred.
            residual=self.data.qfrc_bias-self.data.qfrc_gravcomp
            self.data.ctrl[self.body_actuators]=self._body_hold+residual[self.body_dofs]/self._kp
            self.data.ctrl[self.wheel_actuators]=residual[self.wheel_dofs]/self._drive_gain
            self.data.ctrl[self.gripper_actuators]=self.data.qpos[self.gripper_qids]
            np.clip(self.data.ctrl,self.control_lower,self.control_upper,out=self.data.ctrl)
        else:
            self.model.mj.actuator_gainprm[:]=0;self.model.mj.actuator_biasprm[:]=0
            self._interval_reference=self._interval_wheels=None
        self.support_enabled=enabled
        mujoco.mj_forward(self.model.mj,self.data)

    def _at_rest(self):
        d=self.data
        return bool(np.all(abs(d.qvel[self.body_dofs])<=self._rest_v) and
            np.all(abs(d.qacc[self.body_dofs])<=self._rest_a) and
            np.all(abs(d.qvel[self.wheel_dofs])<=.002) and np.all(abs(d.qacc[self.wheel_dofs])<=.05) and
            np.all(abs(d.qvel[:6])<=.002) and np.all(abs(d.qacc[:6])<=.05))

    def enable_support(self):
        self.observe()
        if self.support_enabled or not self._at_rest():return False
        # SDK-like freeze of this measured state, with no old target replay.
        self._body_hold=self.data.qpos[self.body_qids].copy();self._set_support(True)
        self._interval_reference=JointState.create(self._body_hold)
        self._interval_wheels=JointState.create(self.data.qpos[self.wheel_qids])
        return True

    def freeze_supported_hold(self):
        """Fresh Enable from an aborted park may keep existing motor support.

        No gain cycling or stale target replay. The sole reference owner must
        adopt this measured zero-velocity hold before issuing another interval.
        """
        self.observe()
        if not self.support_enabled or not self._at_rest():return False
        body=JointState.create(self.data.qpos[self.body_qids])
        wheels=JointState.create(self.data.qpos[self.wheel_qids])
        self._body_hold=body.position.copy()
        self._write_reference(self._reference_values(body,wheels))
        self.observe()
        self._interval_reference=body;self._interval_wheels=wheels
        return True

    def disable_at_park(self):
        self.observe()
        # Park arms/neck/lift. Steering need not home or rotate a stopped base.
        if (not self.support_enabled or not self._at_rest() or
                np.any(abs(self.data.qpos[self.body_qids[:17]]-self.park_position[:17])>self.limits.tracking_error[:17])):
            return False
        self._set_support(False)
        return bool(np.all(self.data.actuator_force==0))

    def step(self,reference=None,wheels=None,steps=1):
        if type(steps) is not int or steps<1:raise ValueError('positive_actual_physics_steps_required')
        if not self.support_enabled:
            if reference is not None or wheels is not None:raise ValueError('disabled_actuator_motion_rejected')
            values=None
        else:
            if self.timing_policy!='held_sample_v1':raise ValueError('explicit_current_reference_interval_required')
            reference=JointState.create(self._body_hold) if reference is None else reference
            wheels=JointState.create(np.zeros(3)) if wheels is None else wheels
            values=self._reference_values(reference,wheels)
        return self._integrate(values,steps)

    def _reference_values(self,reference,wheels):
        if type(reference) is not JointState or type(wheels) is not JointState:
            raise ValueError('typed_body_and_wheel_references_required')
        arrays=tuple(np.asarray(getattr(state,key),dtype=float)
            for state in(reference,wheels)for key in('position','velocity','acceleration'))
        if any(value.shape!=(20 if i<3 else 3,)for i,value in enumerate(arrays)):
            raise ValueError('finite_dimensioned_body_wheel_reference_required')
        packed=np.concatenate(arrays)
        if not np.isfinite(packed).all():raise ValueError('finite_dimensioned_body_wheel_reference_required')
        # This one fresh owned buffer snapshots all inputs before integration;
        # its views can also retain the END state without copying it again.
        q,v,a,wp,wv,wa=(packed[:20],packed[20:40],packed[40:60],packed[60:63],packed[63:66],packed[66:69])
        if (np.any(q<self._lower) or np.any(q>self._upper) or np.any(abs(v)>self._rv+1e-9) or
                np.any(abs(wv)>self._wheel_rv+1e-9) or self.reference_constraint_policy=='full_numerical_v1'and
                (np.any(abs(a)>self._ra+1e-9) or np.any(abs(wa)>self._wheel_ra+1e-9))):
            raise ValueError('body_reference_outside_declared_source_or_reference_caps')
        return q,v,a,wp,wv,wa

    def _write_reference(self,values):
        q,v,a,wp,wv,wa=values;m,d=self.model.mj,self.data
        self._desired_v.fill(0);self._desired_a.fill(0)
        self._desired_v[self.body_dofs]=v;self._desired_a[self.body_dofs]=a
        self._desired_v[self.wheel_dofs]=wv;self._desired_a[self.wheel_dofs]=wa
        mujoco.mj_fullM(m,d,self._mass)
        effort=self._mass@self._desired_a+d.qfrc_bias-d.qfrc_gravcomp+m.dof_damping*self._desired_v
        position_effort=effort[self.body_dofs].copy()
        if self.coupling_policy=='measured_root_wheel_coupling_v1':
            position_effort+=self._mass[self._coupling_selection]@(d.qacc[self._unactuated]-self._desired_a[self._unactuated])
        d.ctrl[:]=0
        d.ctrl[self.body_actuators]=q+(self._kv*v+position_effort)/self._kp
        d.ctrl[self.wheel_actuators]=wv+effort[self.wheel_dofs]/self._drive_gain
        d.ctrl[self.gripper_actuators]=d.qpos[self.gripper_qids]
        np.clip(d.ctrl,self.control_lower,self.control_upper,out=d.ctrl)

    def _integrate(self,values,steps,*,acquire=True,retain_control=False):
        m,d=self.model.mj,self.data
        for _ in range(steps):
            if not retain_control:
                d.ctrl[:]=0
                if self.support_enabled:self._write_reference(values)
            if self.observed_stages is None:mujoco.mj_step(m,d)
            else:self.observed_stages.advance(d)
            self.revision+=1
            if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():raise RuntimeError('nonfinite_measured_body')
            # Interval mode still refreshes the full native state here: END
            # feedforward depends on the new mass/bias/acceleration. Only the
            # discarded Python observation copies are skipped. Its coherent
            # END acquisition follows immediately in advance_interval().
            if acquire:observed=self.observe()
            else:
                mujoco.mj_forward(m,d)
                if self.observed_stages is not None:self.observed_stages.capture_after_full_forward(d)
        return self._body_observation(observed)if acquire else None

    def _body_observation(self,observed):
        d=self.data
        body=np.array((d.qpos[self.body_qids],d.qvel[self.body_dofs],d.qacc[self.body_dofs]))
        wheels=np.array((d.qpos[self.wheel_qids],d.qvel[self.wheel_dofs],d.qacc[self.wheel_dofs]))
        if not np.isfinite(body).all()or not np.isfinite(wheels).all():raise ValueError('finite_body_wheel_measurement_required')
        return BodyObservation(observed,JointState(*body),JointState(*wheels),
            d.qfrc_actuator[self.body_dofs].copy(),d.qfrc_actuator[self.wheel_dofs].copy(),self.support_enabled)

    def _reaction_jerk_valid(self,data,prior):
        delta=(data.qacc-prior)/self.limits.physics_period_s
        return bool(np.isfinite(delta).all()and
            np.all(abs(delta[self.body_dofs])<=self.limits.array('jerk'))and
            np.all(abs(delta[self.wheel_dofs])<=self.drive_limits.jerk_rad_s3)and
            np.linalg.norm(delta[:3])<=self.root_limits.linear_jerk_m_s3 and
            np.linalg.norm(delta[3:6])<=self.root_limits.angular_jerk_rad_s3)

    def _bound_wheel_reaction(self,prior,*,target_forwarded=False):
        # Simulator-local response allocation: every trial uses scratch data.
        # Actual qpos/qvel/time/solver state remain the integrated END state.
        m,d=self.model.mj,self.data;probe=self._reaction_probe
        self.reaction_checks+=1
        if target_forwarded:evaluated=d
        else:
            mujoco.mj_copyData(probe,m,d);mujoco.mj_forward(m,probe);evaluated=probe
        delta=(evaluated.qacc-prior)/self.limits.physics_period_s
        if (np.max(abs(delta[self.wheel_dofs]))<=self.drive_limits.jerk_rad_s3 and
                np.linalg.norm(delta[3:6])<=self.root_limits.angular_jerk_rad_s3):return
        self.reaction_attempts+=1;target=d.ctrl.copy();ordinary_acceleration=evaluated.qacc.copy()
        acceleration=ordinary_acceleration[self.wheel_dofs]
        response=np.empty((3,3));probe_effort=1e-3
        for i,actuator in enumerate(self.wheel_actuators):
            mujoco.mj_copyData(probe,m,d)
            probe.ctrl[actuator]+=probe_effort/self._drive_gain[i]
            if target_forwarded:mujoco.mj_forwardSkip(m,probe,mujoco.mjtStage.mjSTAGE_VEL,0)
            else:mujoco.mj_forward(m,probe)
            response[:,i]=(probe.qacc[self.wheel_dofs]-acceleration)/probe_effort
        try:
            if (not np.isfinite(response).all()or
                    np.linalg.cond(response)>1/np.sqrt(np.finfo(float).eps)):
                raise ValueError('ill_conditioned_wheel_response')
            change=np.linalg.solve(response,prior[self.wheel_dofs]-acceleration)
            candidate=target.copy();candidate[self.wheel_actuators]+=change/self._drive_gain
            if (not np.isfinite(candidate).all()or np.any(candidate<self.control_lower)or
                    np.any(candidate>self.control_upper)):raise ValueError('control_bounds')
            mujoco.mj_copyData(probe,m,d);probe.ctrl[:]=candidate
            if target_forwarded:mujoco.mj_forwardSkip(m,probe,mujoco.mjtStage.mjSTAGE_VEL,0)
            else:mujoco.mj_forward(m,probe)
            if (not self._reaction_jerk_valid(probe,prior)or
                    np.any(abs(probe.actuator_force)>np.max(abs(m.actuator_forcerange),axis=1))):
                raise ValueError('infeasible_measured_reaction')
        except (ValueError,np.linalg.LinAlgError,FloatingPointError):
            self.reaction_rejected+=1;return
        # Matching the prior wheel acceleration is a feasible anchor, not a
        # motion target: repeatedly retaining it can accelerate away from a
        # braking reference. Use its remaining complete jerk margin to move
        # back toward the ordinary servo command, then verify the real trial.
        offset=probe.qacc-prior;direction=ordinary_acceleration-probe.qacc
        fraction=1.;dt=self.limits.physics_period_s
        for ids,maximum in ((self.body_dofs,self.limits.array("jerk")*dt),
                (self.wheel_dofs,self.drive_limits.jerk_rad_s3*dt)):
            slope=abs(direction[ids]);moving=slope>0
            if np.any(moving):
                fraction=min(fraction,float(np.min((maximum-abs(offset[ids]))[moving]/slope[moving])))
        for ids,maximum in ((slice(0,3),self.root_limits.linear_jerk_m_s3*dt),
                (slice(3,6),self.root_limits.angular_jerk_rad_s3*dt)):
            slope=np.linalg.norm(direction[ids])
            if slope>0:fraction=min(fraction,(maximum-np.linalg.norm(offset[ids]))/slope)
        # An inward floating-point margin changes no declared numerical limit.
        fraction=max(0.,fraction)*(1.-1e-8)
        if fraction>0:
            progressed=candidate+fraction*(target-candidate)
            mujoco.mj_copyData(probe,m,d);probe.ctrl[:]=progressed
            if target_forwarded:mujoco.mj_forwardSkip(m,probe,mujoco.mjtStage.mjSTAGE_VEL,0)
            else:mujoco.mj_forward(m,probe)
            if (self._reaction_jerk_valid(probe,prior)and
                    np.all(abs(probe.actuator_force)<=np.max(abs(m.actuator_forcerange),axis=1))):
                candidate=progressed
        d.ctrl[:]=candidate;self.reaction_applied+=1
        # Rejection leaves the ordinary control for the unchanged actual guard;
        # there is no retry, authority renewal or unbounded hold here.

    def _capture_forwarded_end(self):
        now_ns=None
        if self.observed_stages is not None:self.observed_stages.capture_after_full_forward(self.data)
        wrists = {}
        for side, site in self.site_ids:
            wrists[side] = (self.data.site_xpos[site].copy(), self.data.site_xmat[site].reshape(3, 3).copy())
        return Observation(time.monotonic_ns() if now_ns is None else now_ns, float(self.data.time), self.revision, self.model.identity, self.data.qpos.copy(), self.data.qvel.copy(), self.data.qacc.copy(), self.data.actuator_force.copy(), self.data.qpos[self.model.qpos_ids].copy(), self.data.qvel[self.model.dof_ids].copy(), self.data.qacc[self.model.dof_ids].copy(), wrists, self.data.qfrc_actuator[self.model.dof_ids].copy(), self.data.xpos[self.base_body_id].copy(), self.data.xmat[self.base_body_id].reshape(3, 3).copy())

    def advance_interval(self,start,end,wheels_start,wheels_end):
        """One2ms interval, no path admission or source authority implied.

        Integrate the START reference. Install the mathematical END control
        before acquiring acceleration/effort at that same measured end state.
        Both endpoints must have been certified by the sole reference owner.
        """
        if self.timing_policy not in ('current_reference_interval_v1','observed_control_interval_v2') or not self.support_enabled:
            raise ValueError('enabled_current_reference_interval_policy_required')
        first=self._reference_values(start,wheels_start)
        last=self._reference_values(end,wheels_end)  # Reject bad END before any integration.
        for expected,actual in ((self._interval_reference,start),(self._interval_wheels,wheels_start)):
            if expected is None or any(not np.less_equal(abs(getattr(expected,k)-getattr(actual,k)),1e-9).all()
                    for k in ('position','velocity','acceleration')):
                raise ValueError('body_interval_start_discontinuous')
        prior_acceleration=self.data.qacc.copy()if self._reaction_probe is not None else None
        # V2 integrates the exact installed control whose acceleration was
        # acquired at the previous END. Recomputing measured-root feedforward
        # at the unchanged state would silently replace it before integration.
        self._integrate(first,1,acquire=False,
            retain_control=self.timing_policy=='observed_control_interval_v2')
        self._write_reference(last)
        if prior_acceleration is None and self.reference_constraint_policy=='joint_position_velocity_v1':
            # Position/velocity/contact stages were just refreshed above.
            # Only ctrl changed: refresh actuation/acceleration and capture
            # that coherent END, without repeating the geometric forward.
            mujoco.mj_forwardSkip(self.model.mj,self.data,mujoco.mjtStage.mjSTAGE_VEL,0)
            observed=self._capture_forwarded_end()
        elif prior_acceleration is None:observed=self.observe()
        else:
            # _integrate just refreshed position/velocity for this MuJoCo model.
            # _write_reference changed ctrl only. Recompute actuation,
            # acceleration, constraints and sensors before coherent capture.
            mujoco.mj_forwardSkip(self.model.mj,self.data,mujoco.mjtStage.mjSTAGE_VEL,0)
            before=self.reaction_applied
            self._bound_wheel_reaction(prior_acceleration,target_forwarded=True)
            # Only an applied correction changes actual ctrl after that forward.
            observed=self.observe()if self.reaction_applied!=before else self._capture_forwarded_end()
        self._interval_reference=JointState(*last[:3])
        self._interval_wheels=JointState(*last[3:])
        return self._body_observation(observed)
