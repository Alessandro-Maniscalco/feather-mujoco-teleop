"""Reproduce431: fresh batch arrival must precede expiry of replaced states."""
from contextlib import nullcontext
from dataclasses import replace
import pytest
from test_actions import ActionRig
from teleop_v2.actions import ActionDispatcher
from teleop_v2.domain import MS
POLICY='complete_owned_ingress_before_expiry_v1'


def delayed_batch():
    r=ActionRig();assert r.send(r.wire_grab()).accepted
    states=[('tracking','left',True),('tracking','right',True),('grip','left',True),('grip','right',False),('focus','global',True),('neutral','global',True)]
    for k,c,v in states:
        r.now+=1000
        assert r.state(k,v,c).accepted
    origin=r.now;acquired=origin+78_700_000;actions=[]
    for k,c,v in states:
        previous=r.states[(k,c)]
        a=r.action(k,c,pressed=v,edge_generation=previous[1],edge_source_ns=previous[2])
        actions.append(replace(a,source_time_ns=acquired))
    r.refresh(origin+167*MS);r.dispatcher.tick(r.now)
    assert r.s.channels['left'].grabbed
    r.refresh(origin+207_629_000)
    return r,actions,origin,acquired


def batch(r):
    # Before implementation this executes the exact old sequential path.
    r.dispatcher.ingress_policy=POLICY
    method=getattr(r.dispatcher,'ingress_batch',None)
    return nullcontext()if method is None else method(lambda:r.now)


def test_exact431_207ms_previous_state_and129ms_new_state_do_not_revoke_intact_grab():
    r,actions,origin,acquired=delayed_batch()
    with batch(r):
        acks=[r.send(a)for a in actions]
    assert r.s.channels['left'].grabbed,'Fresh queued states were expired before admission'
    assert all(a.accepted for a in acks)
    assert r.dispatcher._leases['tracking:left'].source.original==acquired
    assert not r.s.submit_intent(r.intent(source=r.time(origin,epoch='xr')),r.now)
    assert r.s.events[-1].reason=='source_expired'


def test_owner_fence_before_batch_cannot_restore_a_held_grab():
    r,actions,_,_=delayed_batch();r.dispatcher.tick(r.now)
    assert not r.s.channels['left'].grabbed
    with batch(r):
        for a in actions:r.send(a)
    assert not r.s.channels['left'].grabbed
    assert r.s.channels['left'].release_required


def test_missing_correlated_state_still_expires_at200ms():
    r,actions,_,_=delayed_batch()
    with batch(r):r.send(actions[0])
    assert not r.s.channels['left'].grabbed
    assert not r.s.focused


def test_release_and_Stop_take_effect_inside_batch_before_final_expiry_pass():
    r,actions,_,_=delayed_batch()
    with batch(r):
        for a in actions:r.send(a)
        assert r.state('grip',False,'left').accepted
        assert not r.s.channels['left'].grabbed
        assert r.state('b',True).accepted
        assert r.s.stop_latched


def test_default_per_action_expiry_policy_is_unchanged():
    r,actions,_,_=delayed_batch()
    for a in actions:r.send(a)
    assert not r.s.channels['left'].grabbed


def test_nested_or_overfull_handoff_cannot_defer_expiry_without_bound():
    r,_,_,_=delayed_batch()
    with batch(r):
        with pytest.raises(ValueError,match='one_bounded_owned_ingress_batch'):
            with r.dispatcher.ingress_batch(lambda:r.now):pass
        with pytest.raises(ValueError,match='owned_ingress_batch_capacity64'):
            for _ in range(65):r.dispatcher.dispatch_parsed(None,r.now,authenticated_participant='operator',proof=r.proof)
    assert not r.dispatcher._ingress_batch_active
    assert not r.s.channels['left'].grabbed
