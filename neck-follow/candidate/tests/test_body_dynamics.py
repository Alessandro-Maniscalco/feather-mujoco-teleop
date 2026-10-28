"""All actual axes, raw dynamics and independent velocity differences."""
from copy import deepcopy
from dataclasses import replace
import math
import numpy as np
import pytest
from teleop_v2.body_dynamics import DynamicsLimits,BodyMeasuredGuard,WheelLimits,RootLimits
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.body_plant import BodyPlant
from teleop_v2.model import PROJECT
from teleop_v2.motion import JointState,BrakeTrajectory
from teleop_v2.wheel_geometry import POLICY
from test_body_plant import inputs,PARK


@pytest.fixture(scope='module')
def actual(inputs):
    profile,_,q,qids=inputs
    limits=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-rounded-interval-prospective.json')
    body=BodyMotionProfile.load(PROJECT/'profiles/body-motion-rounded-interval-prospective.json')
    p=BodyPlant(profile,body,q,PARK,drive_limits=limits.wheels,wheel_geometry_policy=POLICY,
        coupling_policy='measured_root_wheel_coupling_v1',timing_policy='current_reference_interval_v1')
    for _ in range(500):p.step()
    assert p.enable_support()
    ref=JointState.create(p.data.qpos[p.body_qids]);wheels=JointState.create(p.data.qpos[p.wheel_qids])
    first=p._body_observation(p.observe());second=p.advance_interval(ref,ref,wheels,wheels)
    third=p.advance_interval(ref,ref,wheels,wheels)
    return p,limits,ref,wheels,first,second,third


def test_all_source_actuators_and_both_observation_derivatives_are_guarded(actual):
    p,limits,ref,wheels,a,b,c=actual;guard=BodyMeasuredGuard(p,limits,a)
    result=guard.check(b,ref,wheels)
    assert result.accepted,result.reasons
    result=guard.check(c,ref,wheels)
    assert result.accepted,result.reasons
    assert 'body_velocity_second_difference_jerk'in result.values
    assert 'wheel_velocity_second_difference_jerk'in result.values
    assert 'root_linear_jerk'in result.values and 'root_angular_jerk'in result.values
    assert p.actuation_policy['drive_limits']==limits.wheels.identity
    assert np.array_equal(p.model.mj.actuator_forcerange[p.wheel_actuators,1],np.full(3,5.5))


def change_qacc(o,p,dof,value):
    o.original.qacc[dof]=value
    if dof in p.body_dofs:
        index=list(p.body_dofs).index(dof);o.body.acceleration[index]=value
        if index<14:o.original.arm_acceleration[index]=value
    if dof in p.wheel_dofs:o.wheels.acceleration[list(p.wheel_dofs).index(dof)]=value


@pytest.mark.parametrize('index',range(23))
def test_no_actuated_axis_can_escape_raw_acceleration_and_jerk_checks(actual,index):
    p,limits,ref,wheels,a,b,_=actual;o=deepcopy(b)
    dof=int(np.r_[p.body_dofs,p.wheel_dofs][index])
    bound=p.limits.axes[index].acceleration if index<20 else limits.wheels.acceleration_rad_s2
    change_qacc(o,p,dof,bound*1.01)
    result=BodyMeasuredGuard(p,limits,a).check(o,ref,wheels)
    assert not result.accepted
    assert ('body_acceleration'if index<20 else'wheel_acceleration')in result.reasons
    assert ('body_jerk'if index<20 else'wheel_jerk')in result.reasons


@pytest.mark.parametrize('dof',range(6))
def test_all_free_root_axes_are_guarded_in_dimensioned_norms(actual,dof):
    p,limits,ref,wheels,a,b,_=actual;o=deepcopy(b)
    bound=limits.root.linear_acceleration_m_s2 if dof<3 else limits.root.angular_acceleration_rad_s2
    change_qacc(o,p,dof,bound*1.01)
    result=BodyMeasuredGuard(p,limits,a).check(o,ref,wheels)
    assert not result.accepted
    assert ('root_linear_acceleration'if dof<3 else'root_angular_acceleration')in result.reasons


@pytest.mark.parametrize('fault',['torn','nonfinite','sample_gap','revision','time','identity','quaternion'])
def test_bad_acquisitions_cannot_supply_a_valid_guard_or_poison_the_next_sample(actual,fault):
    p,limits,ref,wheels,a,b,_=actual;o=deepcopy(b);guard=BodyMeasuredGuard(p,limits,a)
    if fault=='torn':o.body.position[16]+=.001
    elif fault=='nonfinite':change_qacc(o,p,int(p.body_dofs[19]),math.nan)
    elif fault=='sample_gap':object.__setattr__(o.original,'revision',a.original.revision+2)
    elif fault=='revision':object.__setattr__(o.original,'revision',a.original.revision)
    elif fault=='time':object.__setattr__(o.original,'simulation_time_s',a.original.simulation_time_s+.004)
    elif fault=='identity':object.__setattr__(o.original,'model_identity','wrong')
    elif fault=='quaternion':o.original.qpos[3]+=.1
    assert not guard.check(o,ref,wheels).accepted
    assert guard.check(b,ref,wheels).accepted


def test_original_observation_mutation_cannot_rewrite_the_jerk_history(actual):
    p,limits,ref,wheels,a,b,_=actual;initial=deepcopy(a);o=deepcopy(b)
    guard=BodyMeasuredGuard(p,limits,initial)
    change_qacc(initial,p,int(p.body_dofs[16]),1.)
    assert guard.check(o,ref,wheels).accepted


def test_drive_caps_bind_actuation_identity_and_reject_before_integration(actual):
    p,limits,ref,wheels,a,b,_=actual
    before=p.observe();control=p.data.ctrl.copy();bad=JointState.create(wheels.position,[5.50001,0.,0.])
    with pytest.raises(ValueError):p.advance_interval(ref,ref,wheels,bad)
    assert p.revision==before.revision and p.data.time==before.simulation_time_s
    assert np.array_equal(p.data.ctrl,control)
    with pytest.raises(ValueError):replace(limits.wheels,effort_nm=5.50001)
    with pytest.raises(ValueError):replace(limits.wheels,reference_velocity_rad_s=10.47)
    with pytest.raises(ValueError):replace(limits.root,linear_velocity_m_s=True)


@pytest.mark.parametrize('velocity',[-5.5,5.5])
@pytest.mark.parametrize('acceleration',[-4.,4.])
def test_extreme_signed_wheel_brakes_respect_finite_time_travel_and_derivatives(actual,velocity,acceleration):
    _,limits,_,_,_,_,_=actual;p=limits.wheels
    state=JointState.create([0.]*3,[velocity]*3,[acceleration]*3)
    stop=BrakeTrajectory(state,p);path=stop.export()
    assert stop.duration<=p.max_brake_time_s
    lo,hi,v,a,j=path.extrema()
    assert max(abs(lo))<=p.max_brake_travel_rad and max(abs(hi))<=p.max_brake_travel_rad
    assert max(v)<=p.velocity_rad_s and max(a)<=p.reference_acceleration_rad_s2+1e-9
    assert max(j)<=p.reference_jerk_rad_s3
    end=path.sample(path.duration)
    assert max(abs(end.velocity))<1e-9 and max(abs(end.acceleration))<1e-9
