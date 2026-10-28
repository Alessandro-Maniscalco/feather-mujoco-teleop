"""Finite wheel expiry, prepared admission, and unrelated-channel independence."""
from dataclasses import replace
import time
import numpy as np
import pytest
from teleop_v2.wheel_references import WheelReferences
from teleop_v2.body_drive import WheelPlanner
from teleop_v2.body_dynamics import DynamicsLimits
from teleop_v2.body_groups import forecast
from teleop_v2.motion import JointState
from teleop_v2.model import PROJECT


def make():
    p=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-rounded-interval-prospective.json').wheels
    return p,WheelReferences(JointState.create([123.,-47.,28.]),p),WheelPlanner(p)


def plan(p,refs,planner,now,delay=0.):
    snap=refs.snapshot(now,delay);state=forecast(snap.context,delay,now,p).sample(0.)
    proposal=planner.propose(state,[2.,-2.,1.],.17,deadline_ns=time.monotonic_ns()+100_000_000)
    assert proposal is not None
    return snap,proposal


def test_actual_original_deadline_brakes_without_position_wrapping_or_renewal():
    p,refs,planner=make();now=1_000_000_000;snap,proposal=plan(p,refs,planner,now)
    prepared=refs.prepare(proposal,snap,now,now+80_000_000);assert prepared is not None
    refs.adopt(prepared)
    for i in range(400):refs.advance(now+(i+1)*2_000_000)
    assert refs.at_rest and refs.reference.deadline_ns==now+80_000_000
    assert refs.state.position[0]>123 and refs.state.position[1]<-47
    assert max(abs(refs.state.velocity))<1e-9
    with pytest.raises(ValueError):refs.adopt(prepared)


@pytest.mark.parametrize('bad',['late','deadline','owner','profile','origin','prefix','end','revision'])
def test_bad_wheel_admission_never_mutates_the_reference(bad):
    p,refs,planner=make();now=1_000_000_000;snap,proposal=plan(p,refs,planner,now)
    deadline=now+200_000_000
    if bad=='late':refs.advance(now+2_000_000);now+=2_000_000
    elif bad=='deadline':deadline=now
    elif bad=='owner':snap=replace(snap,epoch='other')
    elif bad=='profile':proposal=replace(proposal,limits_identity='other')
    elif bad=='origin':refs.reference.state=JointState.create([123.1,-47,28])
    elif bad=='prefix':proposal=replace(proposal,ordinary=proposal.ordinary.slice(.002))
    elif bad=='end':proposal=replace(proposal,scheduled=proposal.ordinary)
    elif bad=='revision':refs.revision+=1
    before=refs.state.position.copy()
    assert refs.prepare(proposal,snap,now,deadline)is None
    assert refs.at_rest and np.array_equal(refs.state.position,before)


def test_foreseen_original_wheel_expiry_does_not_block_a_distinct_fresh_plan():
    from teleop_v2.body_groups import predict_context,context_key
    p,refs,planner=make();now=1_000_000_000;snap,first=plan(p,refs,planner,now)
    prepared=refs.prepare(first,snap,now,now+20_000_000);assert prepared is not None;refs.adopt(prepared)
    for i in range(5):refs.advance(now+(i+1)*2_000_000)
    now+=10_000_000;snap=refs.snapshot(now,.03)
    predicted=predict_context(snap.context,.03,now,p)
    fresh=planner.propose(predicted.state,[-2.,2.,-1.],.1,deadline_ns=time.monotonic_ns()+100_000_000)
    assert fresh is not None
    fresh=replace(fresh,activation_key=context_key({'wheels':predicted},now+30_000_000,0.,names=('wheels',)))
    for i in range(15):refs.advance(now+(i+1)*2_000_000)
    now+=30_000_000
    assert refs.reference.mode!='pursuit'and refs.reference.deadline_ns==1_020_000_000
    assert refs.prepare(replace(fresh,activation_key='f'*64),snap,now,now+150_000_000)is None
    prepared=refs.prepare(fresh,snap,now,now+150_000_000)
    assert prepared is not None;refs.adopt(prepared)
    assert refs.reference.mode=='pursuit'and refs.reference.deadline_ns==now+150_000_000
