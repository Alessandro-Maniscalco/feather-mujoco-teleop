"""Finite proportional wheel motion and stop for a fixed swerve heading.

Three independently timed wheel brakes can demand mutually incompatible root
twists. One scalar curve keeps their signed velocity/acceleration/jerk ratios.
The ordinary deadline is unchanged; the local scalar brake needs no new input.
This grants no source, heading, geometry, actuator or measured-root authority.
"""
import math
import numpy as np
from .model import finite_vector
from .motion import (JointState,MotionGenerator,BrakeTrajectory,PolynomialTrajectory,
                     PolynomialPhase,ReferenceExecutor,brake_bounds)
from .body_polynomial_codec import decode
from .body_groups import BodyReferenceContext,reference_context


class _ScalarProfile:
    names=('wheel_twist',)
    def __init__(self,limits):self.limits=limits
    @property
    def raw(self):return self.limits.raw
    @property
    def reference_velocity(self):return self.limits.reference_velocity[:1]
    @property
    def reference_acceleration(self):return self.limits.reference_acceleration[:1]
    @property
    def reference_jerk(self):return self.limits.reference_jerk[:1]
    @property
    def motion_velocity(self):return self.limits.motion_velocity[:1]
    @property
    def max_brake_time(self):return self.limits.max_brake_time[:1]
    @property
    def max_brake_travel(self):return self.limits.max_brake_travel[:1]


def _direction(state,target=None):
    if type(state)is not JointState:raise ValueError('typed_wheel_motion_origin_required')
    p,v,a=(finite_vector(getattr(state,k),3,'proportional wheel '+k)
        for k in ('position','velocity','acceleration'))
    vectors=[v,a]if target is None else[finite_vector(target,3,'wheel target'),v,a]
    direction=next((x for x in vectors if np.max(abs(x))>1e-12),np.array([1.,0.,0.]))
    index=int(np.argmax(abs(direction)));basis=direction/direction[index]
    if any(np.max(abs(x-basis*x[index]))>1e-10 for x in vectors):
        raise ValueError('wheel_twist_change_requires_completed_stop')
    return basis,index,JointState.create([0.],[v[index]],[a[index]])


def _map(path,position,basis):
    axes=tuple(tuple(PolynomialPhase(phase.duration,float(offset+ratio*phase.position),
        float(ratio*phase.velocity),float(ratio*phase.acceleration),float(ratio*phase.jerk))
        for phase in path.axes[0])for offset,ratio in zip(position,basis))
    return PolynomialTrajectory(path.duration,axes)


class ProportionalWheelBrake:
    def __init__(self,state,limits,*,enforce_envelope=True):
        self.initial=JointState.create(state.position,state.velocity,state.acceleration)
        self.basis,self.index,scalar=_direction(self.initial)
        self.scalar=BrakeTrajectory(scalar,_ScalarProfile(limits),enforce_envelope=enforce_envelope)
        self.duration=self.scalar.duration
        self.envelope_time=None if self.scalar.envelope_time is None else np.repeat(self.scalar.envelope_time,3)
        self.envelope_travel=None if self.scalar.envelope_travel is None else abs(self.basis)*float(self.scalar.envelope_travel[0])
    def sample(self,elapsed):
        s=self.scalar.sample(elapsed)
        return JointState.create(self.initial.position+self.basis*s.position[0],
            self.basis*s.velocity[0],self.basis*s.acceleration[0])
    def export(self):return _map(self.scalar.export(),self.initial.position,self.basis)


class WheelExecutor(ReferenceExecutor):
    def brake(self):
        if self.profile.brake_policy=='independent_axis_v1':return super().brake()
        if self.mode=='braking':return
        self.path=ProportionalWheelBrake(self.state,self.profile)
        self.elapsed=0.;self.mode='braking';self.pursuit_budget_ns=None


def rate_components(limits,state,velocity,horizon):
    from .rate_policy import rate_components as scalar_rate
    basis,index,scalar=_direction(state,velocity)
    result=scalar_rate(MotionGenerator(_ScalarProfile(limits)),scalar,[float(velocity[index])],horizon)
    if result is None:return None
    ordinary,_=result
    own=_map(ordinary,state.position,basis)
    # Build the terminal from the exact mapped endpoint. The owner uses this
    # same law if original time expires at ANY earlier physics quantum.
    return own,own.then(ProportionalWheelBrake(own.sample(own.duration),limits).export())


def proportional_path(path):
    """Owner check: every phase has the same time grid and signed ratios."""
    if type(path)is not PolynomialTrajectory or len(path.axes)!=3:return False
    if any(len(a)!=len(path.axes[0])for a in path.axes):return False
    position=np.array([a[0].position for a in path.axes]);basis=None;index=None
    for phases in zip(*path.axes):
        if len({p.duration for p in phases})!=1:return False
        for field in ('velocity','acceleration','jerk'):
            value=np.array([getattr(p,field)for p in phases])
            if basis is None and max(abs(value))>1e-12:
                index=int(np.argmax(abs(value)));basis=value/value[index]
            if basis is not None and max(abs(value-basis*value[index]))>1e-9:return False
        delta=np.array([p.position for p in phases])-position
        if basis is not None and max(abs(delta-basis*delta[index]))>1e-9:return False
    return True


def bounds(velocity_abs,acceleration_abs,limits):
    # A single normalized scalar drives all axes. Enclose the largest possible
    # scalar state; repeat its time/travel bounds to cover every wheel, even
    # the slower ones whose proportional braking acceleration is smaller.
    v,a=float(max(velocity_abs)),float(max(acceleration_abs))
    t,s,peak=brake_bounds(v,a,limits.reference_acceleration_rad_s2,limits.reference_jerk_rad_s3)
    return tuple(np.full(3,float(x))for x in (t,s,peak))


def predict_context(context,delay_s,submitted_ns,limits):
    """Exact local law, including original expiry and finite-progress budget."""
    if limits.brake_policy=='independent_axis_v1':
        from .body_groups import predict_context as independent
        return independent(context,delay_s,submitted_ns,limits)
    if (type(context)is not BodyReferenceContext or type(delay_s)not in(int,float)or
            not math.isfinite(delay_s)or not 0<=delay_s<=.16 or type(submitted_ns)is not int or submitted_ns<0):
        raise ValueError('finite_wheel_context_and_activation_required')
    dt=limits.raw['physics_period_s'];steps=round(delay_s/dt)
    if abs(steps*dt-delay_s)>1e-10:raise ValueError('whole_activation_physics_quanta_required')
    r=WheelExecutor(context.state.position,limits);r.state=JointState.create(
        context.state.position,context.state.velocity,context.state.acceleration)
    r.mode=context.mode;r.elapsed=context.elapsed_s;r.deadline_ns=context.deadline_ns
    r.pursuit_budget_ns=context.pursuit_budget_ns
    if (type(r.elapsed)not in(int,float)or not math.isfinite(r.elapsed)or r.elapsed<0 or
            type(r.deadline_ns)is not int or not 0<=r.deadline_ns<=(1<<63)-1):
        raise ValueError('original_wheel_context_time_required')
    if r.mode=='pursuit':
        if context.brake_initial is not None or type(r.pursuit_budget_ns)is not int or not 0<=r.pursuit_budget_ns<=200_000_000:
            raise ValueError('original_wheel_progress_budget_required')
        r.path=decode(context.path_bytes)
        if not proportional_path(r.path):raise ValueError('proportional_wheel_path_required')
    elif r.mode=='braking':
        if context.path_bytes is not None or type(context.brake_initial)is not JointState or r.pursuit_budget_ns is not None:
            raise ValueError('canonical_wheel_brake_context_required')
        r.path=ProportionalWheelBrake(context.brake_initial,limits)
    elif r.mode=='hold':
        if (context.path_bytes is not None or context.brake_initial is not None or r.pursuit_budget_ns is not None or
                r.elapsed!=0 or r.deadline_ns!=0 or np.any(r.state.velocity!=0)or np.any(r.state.acceleration!=0)):
            raise ValueError('canonical_wheel_hold_context_required')
    else:raise ValueError('known_wheel_reference_mode_required')
    if r.path is not None:
        if r.elapsed>r.path.duration+1e-12:raise ValueError('wheel_context_elapsed_outside_path')
        actual=r.path.sample(r.elapsed)
        if any(not np.allclose(getattr(actual,k),getattr(r.state,k),rtol=0,atol=1e-9)
                for k in ('position','velocity','acceleration')):raise ValueError('wheel_context_reference_state_drift')
    for step in range(steps):
        if r.mode=='hold':break
        r.advance(dt,submitted_ns+round((step+1)*dt*1e9))
    return reference_context(r,context.path_bytes)
