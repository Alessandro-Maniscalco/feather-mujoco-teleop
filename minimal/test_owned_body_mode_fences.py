"""Owned health-gap withdrawal also revokes finite park and held-Y recovery."""
import time
from dataclasses import replace
import pytest
from test_runtime import rig
from test_collision_recovery import enter
from teleop_v2.y_gesture import EnableDisableRequest


def expired_same_edge(rt,f,stream='tracking:left'):
    d=rt.actions;d.ingress_policy='complete_owned_ingress_before_expiry_v1'
    now=time.monotonic_ns();old=d._leases[stream]
    stale=replace(old.source,earliest_ns=now-201_000_000,latest_ns=now-201_000_000,
                  original_ns=now-201_000_000,proof_expires_ns=now+1_000_000_000)
    d._leases[stream]=replace(old,source=stale)
    kind,side=stream.split(':');before=rt._continuity()
    with d.ingress_batch(time.monotonic_ns):
        ack=f.state(kind,True,side)
    assert ack.accepted and rt._continuity()==before
    return ack


@pytest.mark.parametrize('stream',['focus:global','tracking:left','tracking:right'])
def test_expired_true_health_ends_actual_held_y_recovery(rig,monkeypatch,stream):
    rt,f=rig;enter(rt,f,monkeypatch);f.health()
    oldedge=rt.recovery_y_edge
    expired_same_edge(rt,f,stream)
    assert not rt.collision_recovery and not rt.supervisor.operator_enabled
    assert rt.recovery_blocked_y_edge==oldedge and rt.operations.phase=='supported_hold'
    assert rt.plant.support_enabled
    rt._fence(time.monotonic_ns())
    assert not rt.collision_recovery


@pytest.mark.parametrize('stream',['focus:global','tracking:left','tracking:right'])
def test_expired_true_health_irreversibly_aborts_actual_park(rig,stream):
    rt,f=rig;f.health();now=time.monotonic_ns()
    req=EnableDisableRequest(kind='disable',edge_generation=0,edge_original_ns=now,
        source_original_ns=now,recognized_ns=now,context=rt.operations.context())
    assert rt.request_operation(req,now) and rt.operations.parking
    f.health();operation=rt.operations.operation
    expired_same_edge(rt,f,stream)
    assert not rt.operations.parking and rt.operations.phase=='supported_hold'
    assert rt.operations.operation is operation and rt.plant.support_enabled
    rt._fence(time.monotonic_ns())
    assert not rt.operations.parking


def fresh_same_edge(rt,f):
    d=rt.actions;d.ingress_policy='complete_owned_ingress_before_expiry_v1'
    before=rt._continuity()
    with d.ingress_batch(time.monotonic_ns):
        assert f.state('tracking',True,'left').accepted
    assert rt._continuity()==before


def test_fresh_raw_health_does_not_abort_held_y_recovery(rig,monkeypatch):
    rt,f=rig;enter(rt,f,monkeypatch);f.health()
    fresh_same_edge(rt,f)
    assert rt.collision_recovery and rt._recovery_valid(time.monotonic_ns())


def test_fresh_raw_health_does_not_abort_park(rig):
    rt,f=rig;f.health();now=time.monotonic_ns()
    req=EnableDisableRequest(kind='disable',edge_generation=0,edge_original_ns=now,
        source_original_ns=now,recognized_ns=now,context=rt.operations.context())
    assert rt.request_operation(req,now) and rt.operations.parking
    f.health();fresh_same_edge(rt,f)
    assert rt.operations.parking and rt.plant.support_enabled


def test_preserved_body_runtime_callback_aborts_real_park_and_brakes(rig):
    from types import SimpleNamespace
    from teleop_v2.body_runtime import BodyRuntime
    rt,f=rig;f.health();now=time.monotonic_ns()
    req=EnableDisableRequest(kind='disable',edge_generation=0,edge_original_ns=now,
        source_original_ns=now,recognized_ns=now,context=rt.operations.context())
    assert rt.request_operation(req,now) and rt.operations.parking
    retired=[];events=[]
    owner=SimpleNamespace(body_inputs=rt.body_inputs,operations=rt.operations,body=rt.body,
        wheels=rt.wheels,plant=rt.plant,_retire=retired.append,_record=events.append)
    BodyRuntime._body_health_loss(owner,'base',time.monotonic_ns())
    assert not rt.operations.parking and rt.operations.phase=='supported_hold'
    assert retired==['park_completed_or_aborted'] and events[-1]['kind']=='body_operation_ended'
    assert rt.plant.support_enabled
