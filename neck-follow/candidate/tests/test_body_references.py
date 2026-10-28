"""Exact future activation/dependencies and independent original deadlines."""
from dataclasses import replace
import time
import numpy as np
import pytest
from teleop_v2.body_references import BodyReferences
from teleop_v2.body_groups import INDICES
from test_body_groups import rig,inputs


def propose(rig,refs,group,now,*,delay=.03,duration=.17):
    planner,plant,p,q,_,_=rig;snapshot=refs.snapshot(now,delay)
    goal=refs.state.position[INDICES[group]].copy();goal[0]+=.3 if group=='left'else-.3
    result=planner.propose(group,dict(snapshot.contexts),goal,q,duration,
        submitted_ns=now,delay_s=delay,deadline_ns=time.monotonic_ns()+200_000_000)
    assert result is not None and result.certificate.accepted
    return snapshot,result


def advance(refs,now,steps):
    for _ in range(steps):now+=2_000_000;refs.advance(now)
    return now


def test_another_channels_fresh_commits_never_renew_or_restart_the_expired_left_reference(rig):
    _,plant,p,_,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    snap,left=propose(rig,refs,'left',now);left_deadline=now+100_000_000
    now=advance(refs,now,15);assert refs.commit(left,snap,now,left_deadline)
    snap,right=propose(rig,refs,'right',now)
    now=advance(refs,now,15);assert refs.commit(right,snap,now,now+200_000_000)
    now=advance(refs,now,25)
    assert refs.mode('left')=='braking' and refs.mode('right')=='pursuit'
    assert refs.deadline('left')==left_deadline
    left_hold=None
    for _ in range(4):
        snap,right=propose(rig,refs,'right',now,delay=0.)
        assert refs.commit(right,snap,now,now+200_000_000)
        now=advance(refs,now,50)
        assert refs.deadline('left')==left_deadline and refs.mode('left')!='pursuit'
        if refs.mode('left')=='hold':
            if left_hold is None:left_hold=refs.state.position[:7].copy()
            assert np.array_equal(refs.state.position[:7],left_hold)
    assert left_hold is not None


def test_late_wrong_owner_changed_dependency_or_bad_proof_never_changes_a_reference(rig):
    _,plant,p,_,initial,_=rig;now=1_000_000_000
    refs=BodyReferences(initial,p,plant.model.identity);snap,plan=propose(rig,refs,'left',now)
    now=advance(refs,now,16);before=refs.state
    assert not refs.commit(plan,snap,now,now+200_000_000)  # One actual step late despite identical holds.
    assert np.array_equal(refs.state.position,before.position)
    other=BodyReferences(initial,p,plant.model.identity)
    assert not other.commit(plan,snap,now,now+200_000_000)
    snap,plan=propose(rig,refs,'left',now,delay=0.)
    for certificate in (replace(plan.certificate,model_identity='wrong'),
            replace(plan.certificate,minimum_margin_m=float('nan')),
            replace(plan.certificate,horizon_s=float('nan')),replace(plan.certificate,accepted=False)):
        assert not refs.commit(replace(plan,certificate=certificate),snap,now,now+200_000_000)
    right_snap,right=propose(rig,refs,'right',now,delay=0.)
    assert refs.commit(right,right_snap,now,now+200_000_000)
    assert not refs.commit(plan,snap,now,now+200_000_000)
    assert refs.mode('left')=='hold'


def test_context_mutation_and_expired_absolute_deadline_cannot_gain_a_new_budget(rig):
    _,plant,p,_,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    snap,plan=propose(rig,refs,'left',now,delay=0.)
    assert not refs.commit(plan,snap,now,now)
    dict(snap.contexts)['head'].state.position[0]+=.001
    assert not refs.commit(plan,snap,now,now+200_000_000)
    assert refs.at_rest
    with pytest.raises(ValueError):refs.snapshot(now,.001)


def test_global_brake_rejects_pending_dependencies_and_reaches_finite_hold(rig):
    _,plant,p,_,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    snap,plan=propose(rig,refs,'left',now,delay=0.)
    assert refs.commit(plan,snap,now,now+200_000_000)
    now=advance(refs,now,20)
    pending,result=propose(rig,refs,'right',now,delay=0.)
    refs.brake()
    assert not refs.commit(result,pending,now,now+200_000_000)
    now=advance(refs,now,400)
    assert refs.at_rest and max(abs(refs.state.velocity))<1e-9 and max(abs(refs.state.acceleration))<1e-9


def test_already_at_goal_torso_hold_has_a_valid_certified_prefix_and_can_be_admitted(rig):
    planner,plant,p,q,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    snap=refs.snapshot(now,0.)
    result=planner.propose('torso',dict(snap.contexts),initial.position[16:17],q,.17,
        submitted_ns=now,delay_s=0.,deadline_ns=time.monotonic_ns()+200_000_000)
    assert result is not None and result.certificate.accepted
    assert refs.commit(result,snap,now,now+200_000_000)
    advance(refs,now,15)
    assert np.array_equal(refs.state.position,initial.position)
    assert max(abs(refs.state.velocity))==0 and max(abs(refs.state.acceleration))==0


def test_repeated_constant_goal_preserves_exact_certified_phase_prefix_through_terminal_roundoff(rig):
    planner,plant,p,q,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    goal=initial.position[:7].copy();goal[0]+=.3;goal[1]+=.2
    for _ in range(50):
        snap=refs.snapshot(now,0.)
        result=planner.propose('left',dict(snap.contexts),goal,q,.17,submitted_ns=now,
            delay_s=0.,deadline_ns=time.monotonic_ns()+200_000_000)
        assert result is not None and result.certificate.accepted
        assert refs.commit(result,snap,now,now+200_000_000),refs.last_rejection
        now=advance(refs,now,15)
    assert np.allclose(refs.state.position[:7],goal,atol=1e-9,rtol=0)
