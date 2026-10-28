"""Explicit wheel/root dynamics and complete actual2ms sample guard.

These prospective simulation limits do not grant source/path authority or
qualify physical SDK dynamics. Wheel roll invariance removes only a geometric
coordinate, never its derivative/effort/stopping obligations.
"""
from dataclasses import asdict,dataclass
import hashlib,json,math
from pathlib import Path
import numpy as np
from .motion import JointState
from .plant import Observation


def _positive(instance):
    if any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in asdict(instance).values()):
        raise ValueError('finite_positive_dimensioned_body_dynamics_required')


@dataclass(frozen=True)
class WheelLimits:
    velocity_rad_s: float
    acceleration_rad_s2: float
    jerk_rad_s3: float
    effort_nm: float
    reference_velocity_rad_s: float
    reference_acceleration_rad_s2: float
    reference_jerk_rad_s3: float
    tracking_velocity_rad_s: float
    max_brake_time_s: float
    max_brake_travel_rad: float
    brake_policy: str = 'independent_axis_v1'

    def __post_init__(self):
        if type(self.brake_policy)is not str or self.brake_policy not in ('independent_axis_v1','proportional_twist_v1'):
            raise ValueError('explicit_wheel_brake_policy_required')
        if any(type(v)not in(int,float)or not math.isfinite(v)or v<=0
                for k,v in asdict(self).items()if k!='brake_policy'):
            raise ValueError('finite_positive_dimensioned_body_dynamics_required')
        if (self.velocity_rad_s>10.47 or self.acceleration_rad_s2>30 or self.effort_nm>5.5 or
                self.reference_velocity_rad_s+self.reference_acceleration_rad_s2**2/(2*self.reference_jerk_rad_s3)>self.velocity_rad_s or
                self.reference_acceleration_rad_s2>self.acceleration_rad_s2 or self.reference_jerk_rad_s3>self.jerk_rad_s3):
            raise ValueError('source_wheel_caps_and_reference_reserve_required')

    @property
    def names(self):return ('BpR','BpL','BpC')
    @property
    def reference_velocity(self):return np.full(3,self.reference_velocity_rad_s)
    @property
    def reference_acceleration(self):return np.full(3,self.reference_acceleration_rad_s2)
    @property
    def reference_jerk(self):return np.full(3,self.reference_jerk_rad_s3)
    @property
    def motion_velocity(self):return np.full(3,self.velocity_rad_s)
    @property
    def max_brake_time(self):return np.full(3,self.max_brake_time_s)
    @property
    def max_brake_travel(self):return np.full(3,self.max_brake_travel_rad)
    @property
    def raw(self):return dict(physics_period_s=.002,executor_period_s=.03,max_candidate_s=.2,
        max_brake_s=self.max_brake_time_s,reference_horizon_policy='source_and_simulation_budget_v2')
    @property
    def identity(self):
        record=asdict(self)
        if self.brake_policy=='independent_axis_v1':record.pop('brake_policy')
        return hashlib.sha256(json.dumps(record,sort_keys=True).encode()).hexdigest()


@dataclass(frozen=True)
class RootLimits:
    linear_velocity_m_s: float
    linear_acceleration_m_s2: float
    linear_jerk_m_s3: float
    angular_velocity_rad_s: float
    angular_acceleration_rad_s2: float
    angular_jerk_rad_s3: float
    max_brake_time_s: float
    max_linear_brake_travel_m: float
    max_angular_brake_travel_rad: float

    def __post_init__(self):_positive(self)


@dataclass(frozen=True)
class DynamicsLimits:
    wheels: WheelLimits
    root: RootLimits

    def __post_init__(self):
        if type(self.wheels) is not WheelLimits or type(self.root) is not RootLimits:
            raise ValueError('typed_wheel_and_root_limits_required')

    @classmethod
    def load(cls,path):
        raw=json.loads(Path(path).read_text())
        if (type(raw) is not dict or set(raw)!={'schema','qualification','wheels','root'} or
                raw['schema']!='body-dynamics-limits-v1' or raw['qualification']!='PROSPECTIVE_NOT_RUNTIME_AUTHORITY'):
            raise ValueError('explicit_prospective_body_dynamics_descriptor_required')
        try:return cls(WheelLimits(**raw['wheels']),RootLimits(**raw['root']))
        except (KeyError,TypeError)as error:raise ValueError('strict_dimensioned_body_dynamics_fields_required')from error

    @property
    def identity(self):return hashlib.sha256(json.dumps(asdict(self),sort_keys=True).encode()).hexdigest()


@dataclass(frozen=True)
class GuardResult:
    accepted: bool
    reasons: tuple
    values: dict


class BodyMeasuredGuard:
    def __init__(self,plant,limits,initial,*,backend='python_v1'):
        from .body_plant import BodyPlant
        if (type(plant) is not BodyPlant or type(limits) is not DynamicsLimits or
                plant.drive_limits!=limits.wheels or type(backend)is not str or backend not in ('python_v1','native_numeric_v1')):
            raise ValueError('matching_complete_body_actuation_and_dynamics_required')
        self.plant,self.limits=plant,limits
        self.identity=hashlib.sha256((plant.model.identity+':'+limits.identity).encode()).hexdigest()
        if self._coherence(initial):raise ValueError('coherent_finite_initial_body_observation_required')
        self._remember(initial);self.previous_velocity=None
        self._numeric=None;self.backend_diagnostics=dict(policy=backend)
        if backend=='native_numeric_v1':
            from .body_numeric_guard import NumericGuard
            self._numeric=NumericGuard(plant,limits)
            self.backend_diagnostics.update(self._numeric.diagnostics)
            self.identity=hashlib.sha256((self.identity+':'+self._numeric.diagnostics['key']+':'+
                self._numeric.diagnostics['binary_sha256']).encode()).hexdigest()

    def _remember(self,o):
        raw=o.original
        self.last_revision,self.last_simulation,self.last_sample=raw.revision,raw.simulation_time_s,raw.sample_ns
        self.last_acceleration=raw.qacc.copy();self.last_velocity=raw.qvel.copy()

    def _coherence(self,o):
        from .body_plant import BodyObservation
        p=self.plant
        if type(o) is not BodyObservation or type(o.original) is not Observation:return True
        raw=o.original
        arrays=(raw.qpos,raw.qvel,raw.qacc,raw.actuator_force,o.body.position,o.body.velocity,o.body.acceleration,
                o.wheels.position,o.wheels.velocity,o.wheels.acceleration,o.body_effort,o.wheel_effort)
        sizes=(p.model.mj.nq,p.model.mj.nv,p.model.mj.nv,p.model.mj.nu,20,20,20,3,3,3,20,3)
        if (raw.model_identity!=p.model.identity or type(raw.revision) is not int or raw.revision<0 or
                type(raw.sample_ns) is not int or raw.sample_ns<0 or
                type(raw.simulation_time_s) not in (float,int) or not math.isfinite(raw.simulation_time_s) or
                raw.simulation_time_s<0 or type(o.support_enabled) is not bool or
                any(type(a) is not np.ndarray or a.shape!=(n,) or a.dtype!=np.float64 for a,n in zip(arrays,sizes))):return True
        numeric=getattr(self,'_numeric',None)
        if numeric is not None:
            coherent=numeric.coherent(o)
            if coherent is not None:
                return not coherent or abs(float(raw.qpos[3:7]@raw.qpos[3:7])-1)>1e-8
        if not np.isfinite(np.concatenate(arrays)).all():return True
        if abs(float(raw.qpos[3:7]@raw.qpos[3:7])-1)>1e-8:return True
        if any(not np.array_equal(a,b)for a,b in (
                (raw.arm_position,raw.qpos[p.model.qpos_ids]),(raw.arm_velocity,raw.qvel[p.model.dof_ids]),
                (raw.arm_acceleration,raw.qacc[p.model.dof_ids]))):return True
        measured=np.concatenate((o.body.position,o.body.velocity,o.body.acceleration,o.wheels.position,
            o.wheels.velocity,o.wheels.acceleration,o.body_effort,o.wheel_effort))
        selected=np.concatenate((raw.qpos[p.body_qids],raw.qvel[p.body_dofs],raw.qacc[p.body_dofs],
            raw.qpos[p.wheel_qids],raw.qvel[p.wheel_dofs],raw.qacc[p.wheel_dofs],
            raw.actuator_force[p.body_actuators],raw.actuator_force[p.wheel_actuators]))
        return not np.array_equal(measured,selected)

    def check(self,o,reference,wheels):
        if self._coherence(o):return GuardResult(False,('incoherent_or_nonfinite_body_observation',),{})
        raw=o.original;p=self.plant;d=self.limits;dt=p.limits.physics_period_s
        if (raw.revision!=self.last_revision+1 or
                abs(raw.simulation_time_s-self.last_simulation-dt)>1e-10 or
                raw.sample_ns<=self.last_sample):
            return GuardResult(False,('missing_or_nonadvancing_actual_physics_sample',),{})
        if type(reference) is not JointState or type(wheels) is not JointState:
            return GuardResult(False,('invalid_body_or_wheel_reference',),{})
        finite=None if self._numeric is None else self._numeric.finite_references(reference,wheels)
        if finite is None and any(type(a) is not np.ndarray or a.shape!=(n,) or a.dtype!=np.float64 or not np.isfinite(a).all()
                for s,n in ((reference,20),(wheels,3))for a in(s.position,s.velocity,s.acceleration)):
            return GuardResult(False,('invalid_body_or_wheel_reference',),{})
        if self._numeric is not None:
            reasons,values=self._numeric.check(o,reference,wheels,self.last_velocity,self.last_acceleration,self.previous_velocity)
            self.previous_velocity=self.last_velocity.copy();self._remember(o)
            return GuardResult(not reasons,reasons,values)
        values={};reasons=[]
        def bound(name,actual,maximum):
            values[name]=np.abs(actual).copy()
            if (values[name]>maximum+1e-8).any():reasons.append(name)
        for name,actual in (('velocity',o.body.velocity),('acceleration',o.body.acceleration),
                ('jerk',(o.body.acceleration-self.last_acceleration[p.body_dofs])/dt),('effort',o.body_effort)):
            bound('body_'+name,actual,p.limits.array(name))
        bound('body_tracking',o.body.position-reference.position,p.limits.tracking_error)
        if np.any(o.body.position<p.limits.lower)or np.any(o.body.position>p.limits.upper):reasons.append('body_joint_reserve')
        for name,actual,maximum in (
                ('wheel_velocity',o.wheels.velocity,d.wheels.velocity_rad_s),
                ('wheel_acceleration',o.wheels.acceleration,d.wheels.acceleration_rad_s2),
                ('wheel_jerk',(o.wheels.acceleration-self.last_acceleration[p.wheel_dofs])/dt,d.wheels.jerk_rad_s3),
                ('wheel_effort',o.wheel_effort,d.wheels.effort_nm),
                ('wheel_tracking_velocity',o.wheels.velocity-wheels.velocity,d.wheels.tracking_velocity_rad_s)):
            bound(name,actual,maximum)
        # Norms are invariant under the source free-joint angular basis.
        for group,ix,unit in (('linear',slice(0,3),'m'),('angular',slice(3,6),'rad')):
            for name,actual in (('velocity',raw.qvel[ix]),('acceleration',raw.qacc[ix]),
                    ('jerk',(raw.qacc[ix]-self.last_acceleration[ix])/dt)):
                suffix={'velocity':'_s','acceleration':'_s2','jerk':'_s3'}[name]
                bound('root_'+group+'_'+name,np.linalg.norm(actual),getattr(d.root,group+'_'+name+'_'+unit+suffix))
        # Independent recorded velocity differences supplement, never replace,
        # the coherent analytic acceleration/jerk checks above.
        dv=(raw.qvel-self.last_velocity)/dt
        bound('body_velocity_difference_acceleration',dv[p.body_dofs],p.limits.array('acceleration'))
        bound('wheel_velocity_difference_acceleration',dv[p.wheel_dofs],d.wheels.acceleration_rad_s2)
        bound('root_linear_velocity_difference_acceleration',np.linalg.norm(dv[:3]),d.root.linear_acceleration_m_s2)
        bound('root_angular_velocity_difference_acceleration',np.linalg.norm(dv[3:6]),d.root.angular_acceleration_rad_s2)
        if self.previous_velocity is not None:
            ddv=(raw.qvel-2*self.last_velocity+self.previous_velocity)/dt**2
            bound('body_velocity_second_difference_jerk',ddv[p.body_dofs],p.limits.array('jerk'))
            bound('wheel_velocity_second_difference_jerk',ddv[p.wheel_dofs],d.wheels.jerk_rad_s3)
            bound('root_linear_velocity_second_difference_jerk',np.linalg.norm(ddv[:3]),d.root.linear_jerk_m_s3)
            bound('root_angular_velocity_second_difference_jerk',np.linalg.norm(ddv[3:6]),d.root.angular_jerk_rad_s3)
        if not o.support_enabled and np.any(raw.actuator_force!=0):reasons.append('disabled_actuator_force')
        self.previous_velocity=self.last_velocity.copy();self._remember(o)
        return GuardResult(not reasons,tuple(reasons),values)
