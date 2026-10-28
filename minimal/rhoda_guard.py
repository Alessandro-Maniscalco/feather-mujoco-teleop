"""Current joint constraints and coherent samples; no stopping/tracking proof."""
import hashlib
import math
import time
import numpy as np
from teleop_v2.body_dynamics import GuardResult
from teleop_v2.body_plant import BodyObservation
from teleop_v2.motion import JointState
from teleop_v2.plant import Observation

class RhodaJointGuard:
    def __init__(self,plant,limits,initial):
        self.plant,self.limits=plant,limits
        self.backend_diagnostics=dict(policy='rhoda_joint_numpy_v1',stopping_guarantee=False)
        self.identity=hashlib.sha256((plant.model.identity+':'+limits.identity+':rhoda_joint_numpy_v1').encode()).hexdigest()
        self.lower=plant.model.mj.jnt_range[plant.body_jids,0].copy()
        self.upper=plant.model.mj.jnt_range[plant.body_jids,1].copy()
        if self._incoherent(initial):raise ValueError('coherent_finite_initial_body_observation_required')
        self._remember(initial)

    def _remember(self,o):
        raw=o.original
        self.last_revision,self.last_simulation,self.last_sample=raw.revision,raw.simulation_time_s,raw.sample_ns

    def _incoherent(self,o):
        p=self.plant
        if type(o)is not BodyObservation or type(o.original)is not Observation:return True
        raw=o.original
        arrays=(raw.qpos,raw.qvel,raw.qacc,raw.actuator_force,o.body.position,o.body.velocity,o.body.acceleration,
            o.wheels.position,o.wheels.velocity,o.wheels.acceleration,o.body_effort,o.wheel_effort,
            raw.arm_position,raw.arm_velocity,raw.arm_acceleration,raw.arm_effort)
        sizes=(p.model.mj.nq,p.model.mj.nv,p.model.mj.nv,p.model.mj.nu,20,20,20,3,3,3,20,3,14,14,14,14)
        if (raw.model_identity!=p.model.identity or type(raw.revision)is not int or raw.revision<0 or
            type(raw.sample_ns)is not int or not 0<=raw.sample_ns<=time.monotonic_ns() or
            type(raw.simulation_time_s)not in(float,int) or not math.isfinite(raw.simulation_time_s) or raw.simulation_time_s<0 or
            type(o.support_enabled)is not bool or
            any(type(a)is not np.ndarray or a.shape!=(n,) or a.dtype!=np.float64 for a,n in zip(arrays,sizes))):return True
        if not np.isfinite(np.concatenate(arrays)).all()or abs(float(raw.qpos[3:7]@raw.qpos[3:7])-1)>1e-8:return True
        pairs=((raw.arm_position,raw.qpos[p.model.qpos_ids]),(raw.arm_velocity,raw.qvel[p.model.dof_ids]),
            (raw.arm_acceleration,raw.qacc[p.model.dof_ids]),(raw.arm_effort,o.body_effort[:14]),
            (o.body.position,raw.qpos[p.body_qids]),(o.body.velocity,raw.qvel[p.body_dofs]),
            (o.body.acceleration,raw.qacc[p.body_dofs]),(o.wheels.position,raw.qpos[p.wheel_qids]),
            (o.wheels.velocity,raw.qvel[p.wheel_dofs]),(o.wheels.acceleration,raw.qacc[p.wheel_dofs]),
            (o.body_effort,raw.actuator_force[p.body_actuators]),(o.wheel_effort,raw.actuator_force[p.wheel_actuators]))
        return any(not np.array_equal(a,b)for a,b in pairs)

    def rejected(self,reference):
        p=self.plant.limits
        return ((reference.position<p.lower)|(reference.position>p.upper)|
            (abs(reference.velocity)>p.reference_velocity+1e-9))

    @staticmethod
    def _finite_reference(state,n):
        return type(state)is JointState and all(type(a)is np.ndarray and a.shape==(n,) and a.dtype==np.float64 and np.isfinite(a).all()
            for a in(state.position,state.velocity,state.acceleration))

    def check(self,o,reference,wheels):
        if self._incoherent(o):return GuardResult(False,('incoherent_or_nonfinite_body_observation',),{})
        raw=o.original;p=self.plant;d=self.limits
        if (raw.revision!=self.last_revision+1 or abs(raw.simulation_time_s-self.last_simulation-p.limits.physics_period_s)>1e-10 or
            raw.sample_ns<=self.last_sample):return GuardResult(False,('missing_or_nonadvancing_actual_physics_sample',),{})
        if not self._finite_reference(reference,20)or not self._finite_reference(wheels,3):
            return GuardResult(False,('invalid_body_or_wheel_reference',),{})
        reasons=[]
        values=dict(body_velocity=abs(o.body.velocity).copy(),body_effort=abs(o.body_effort).copy(),
            wheel_velocity=abs(o.wheels.velocity).copy(),wheel_effort=abs(o.wheel_effort).copy())
        for name,cap in (('body_velocity',p.limits.motion_velocity),('body_effort',p.limits.array('effort')),
            ('wheel_velocity',d.wheels.velocity_rad_s),('wheel_effort',d.wheels.effort_nm)):
            if np.any(values[name]>cap+1e-8):reasons.append(name)
        if np.any(o.body.position<self.lower)or np.any(o.body.position>self.upper):reasons.append('body_joint_position')
        if np.any(reference.position<p.limits.lower)or np.any(reference.position>p.limits.upper):reasons.append('reference_joint_position')
        if np.any(abs(reference.velocity)>p.limits.reference_velocity+1e-9):reasons.append('body_reference_velocity')
        if np.any(abs(wheels.velocity)>d.wheels.reference_velocity_rad_s+1e-9):reasons.append('wheel_reference_velocity')
        if not o.support_enabled and np.any(raw.actuator_force!=0):reasons.append('disabled_actuator_force')
        self._remember(o)
        return GuardResult(not reasons,tuple(reasons),values)
