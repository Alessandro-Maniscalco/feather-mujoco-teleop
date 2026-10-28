"""One root twist through ordinary motion, expiry and every local interruption."""
from dataclasses import replace
import time
import numpy as np
import pytest
from teleop_v2.body_dynamics import DynamicsLimits
from teleop_v2.body_drive import WheelPlanner
from teleop_v2.wheel_references import WheelReferences
from teleop_v2.wheel_motion import ProportionalWheelBrake,predict_context,proportional_path,bounds
from teleop_v2.body_groups import context_key,reference_context
from teleop_v2.motion import JointState
from teleop_v2.model import PROJECT


@pytest.fixture
def limits():
    return DynamicsLimits.load(PROJECT/'profiles/body-dynamics-proportional-wheels-prospective.json').wheels


@pytest.mark.parametrize('target',[(3.,3.,3.),(2.,-2.,1.03),(-2.,2.,-1.03),(5.5,0.,-5.5)])
def test_entire_wheel_curve_and_every_interrupt_preserve_signed_ratios_and_original_caps(limits,target):
    target=np.array(target);basis=target/target[np.argmax(abs(target))]
    origin=JointState.create([123.,-47.,28.]);plan=WheelPlanner(limits).propose(
        origin,target,.17,deadline_ns=time.monotonic_ns()+200_000_000)
    assert plan is not None and proportional_path(plan.scheduled)
    assert plan.limits_identity==limits.identity
    for t in np.arange(0.,plan.scheduled.duration+.0001,.002):
        state=plan.scheduled.sample(t)
        i=int(np.argmax(abs(target)))
        assert np.allclose(state.velocity,basis*state.velocity[i],atol=1e-12,rtol=0)
        assert np.allclose(state.acceleration,basis*state.acceleration[i],atol=1e-12,rtol=0)
        local=ProportionalWheelBrake(state,limits)
        assert local.duration<=limits.max_brake_time_s
        end=local.sample(local.duration)
        assert max(abs(end.velocity))==0 and max(abs(end.acceleration))==0
        assert max(abs(end.position-state.position))<=limits.max_brake_travel_rad
        _,_,v,a,j=local.export().extrema()
        assert max(v)<=limits.velocity_rad_s+1e-9
        assert max(a)<=limits.reference_acceleration_rad_s2+1e-9
        assert max(j)<=limits.reference_jerk_rad_s3+1e-9
        bound_t,bound_s,_=bounds(abs(state.velocity),abs(state.acceleration),limits)
        assert local.duration<=min(bound_t)+1e-9
        assert max(abs(end.position-state.position))<=min(bound_s)+1e-9


def test_original_expiry_prediction_matches_the_actual_coupled_brake_and_cannot_renew_it(limits):
    refs=WheelReferences(JointState.create([123.,-47.,28.]),limits);now=1_000_000_000
    snap=refs.snapshot(now,0.);plan=WheelPlanner(limits).propose(refs.state,[2.,-2.,1.],.17,
        deadline_ns=time.monotonic_ns()+200_000_000)
    prepared=refs.prepare(plan,snap,now,now+24_000_000);assert prepared is not None;refs.adopt(prepared)
    for i in range(5):refs.advance(now+(i+1)*2_000_000)
    snapshot=refs.snapshot(now+10_000_000,.03)
    predicted=predict_context(snapshot.context,.03,now+10_000_000,limits)
    for i in range(15):refs.advance(now+10_000_000+(i+1)*2_000_000)
    actual=reference_context(refs.reference,refs.path_bytes)
    assert context_key({'wheels':predicted},now+40_000_000,0.,names=('wheels',))==context_key(
        {'wheels':actual},now+40_000_000,0.,names=('wheels',))
    assert actual.mode=='braking'and actual.deadline_ns==now+24_000_000
    for i in range(500):refs.advance(now+40_000_000+(i+1)*2_000_000)
    assert refs.at_rest and refs.reference.deadline_ns==now+24_000_000


def test_different_twist_is_rejected_while_moving_and_independent_profile_is_distinct(limits):
    assert limits.identity!=replace(limits,brake_policy='independent_axis_v1').identity
    state=JointState.create([0.]*3,[2.,-2.,1.],[.2,-.2,.1])
    assert WheelPlanner(limits).propose(state,[2.,2.,2.],.1,
        deadline_ns=time.monotonic_ns()+200_000_000)is None
    with pytest.raises(ValueError,match='completed_stop'):
        ProportionalWheelBrake(JointState.create([0.]*3,[2.,-2.,1.],[.2,-.2,.2]),limits)


def test_a_valid_but_independent_wheel_graph_cannot_enter_coupled_execution(limits):
    refs=WheelReferences(JointState.create([0.]*3),limits);now=1_000_000_000;snap=refs.snapshot(now,0.)
    independent=replace(limits,brake_policy='independent_axis_v1')
    old=WheelPlanner(independent).propose(refs.state,[2.,-2.,1.],.17,
        deadline_ns=time.monotonic_ns()+200_000_000)
    assert old is not None and not proportional_path(old.scheduled)
    assert refs.prepare(replace(old,limits_identity=limits.identity),snap,now,now+200_000_000)is None
    assert refs.at_rest
