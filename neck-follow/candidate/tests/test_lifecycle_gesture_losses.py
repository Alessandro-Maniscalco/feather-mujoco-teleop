"""Real action wire and selected complete-ingress policy; virtual plant observations."""
from contextlib import nullcontext
from dataclasses import replace
import pytest
from test_enable_actions import OperationRig
from test_owned_ingress_batch import batch
from teleop_v2.actions import encode_ack, decode_ack
from teleop_v2.domain import MS

@pytest.mark.parametrize('batched',[False,True])
@pytest.mark.parametrize('kind,side',[('focus','global'),('tracking','left'),('tracking','right')])
def test_undelivered_enable_then_true_health_loss_requires_new_y_release(batched,kind,side):
    r=OperationRig();r.pulse(False)
    r.refresh(r.now+MS)
    lost=r.action('y',pressed=True,edge_generation=1,edge_source_ns=r.now)
    # Retain the actual undelivered first press, then acquire its later held
    # state. No first-press packet or ACK was delivered to the owner.
    r.states[('y','global')]=(True,1,lost.edge_source_ns)
    with batch(r) if batched else nullcontext():
        r.now+=1000;loss=r.state(kind,False,side)
        assert loss.accepted
        r.now+=1000;assert r.state(kind,True,side).accepted
        r.now+=1000;held=r.state('y',True)
    assert decode_ack(encode_ack(held))==held
    assert not r.s.operator_enabled
    assert not r.requests
    r.enable()
    assert r.s.operator_enabled

def test_undelivered_press_then_short_intact_session_delivery_is_not_a_health_loss():
    r=OperationRig();r.pulse(False);r.refresh(r.now+MS)
    lost=r.action('y',pressed=True,edge_generation=1,edge_source_ns=r.now)
    r.states[('y','global')]=(True,1,lost.edge_source_ns)
    r.now+=1000;held=r.state('y',True)
    assert held.accepted and held.reason=='enable_acknowledged'
    assert r.requests[0].edge_original_ns==lost.edge_source_ns

@pytest.mark.parametrize('kind,side',[('focus','global'),('tracking','left'),('tracking','right')])
def test_explicit_loss_inside_complete_batch_cancels_disable_hold(kind,side):
    r=OperationRig();r.enable();r.pulse(False);r.pulse(True)
    for _ in range(20):r.pulse(True)
    with batch(r):
        r.now+=1000;assert r.state(kind,False,side).accepted
        r.now+=1000;assert r.state(kind,True,side).accepted
    for _ in range(70):r.pulse(True)
    assert [x.kind for x in r.requests]==['enable']

@pytest.mark.parametrize('kind,side,loss',[('focus','global',False),('tracking','left',False),
    ('tracking','right',False),('neutral','global',False),('grip','left',True),('grip','right',True)])
def test_explicit_loss_inside_complete_batch_cancels_stopped_reset_hold(kind,side,loss):
    from test_actions import ActionRig
    r=ActionRig();r.stop_ready();r.refresh();assert r.state('b',True).accepted
    with batch(r):
        r.now+=1000;r.state(kind,loss,side)
        r.now+=1000;r.state(kind,not loss,side)
    for _ in range(23):
        r.refresh(r.now+100*MS);r.rest();r.heartbeat_inputs()
        r.state('b',True)
    r.refresh();ack=r.state('b',False)
    assert ack.reason!='reset_acknowledged'
    assert r.s.stop_latched
