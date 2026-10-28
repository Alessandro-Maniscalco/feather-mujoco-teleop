"""Pure source-bound reset/reconnect checks; no plant or transport peer."""
from dataclasses import replace
import pytest
from teleop_v2.transport import ClockProof
from test_actions import ActionRig

@pytest.mark.parametrize('stop_first',[False,True])
@pytest.mark.parametrize('kind', ['stop','b_press','b_release','calibrate','y_press','tracking'])
def test_retired_session_packet_cannot_mutate_new_disarmed_session(stop_first,kind):
    rig=ActionRig(require_enable=True)
    if stop_first:rig.stop_ready()
    kwargs={}
    channel='global'
    action_type=kind
    if kind=='b_press':action_type='b';kwargs=dict(pressed=True,edge_generation=0,edge_source_ns=rig.now)
    elif kind=='b_release':action_type='b';kwargs=dict(pressed=False,edge_generation=0,edge_source_ns=rig.now)
    elif kind=='y_press':action_type='y';kwargs=dict(pressed=True,edge_generation=0,edge_source_ns=rig.now)
    elif kind=='tracking':channel='left';kwargs=dict(pressed=True,edge_generation=0,edge_source_ns=rig.now)
    retired=rig.action(action_type,channel,**kwargs)
    s=rig.s; old_session=s.session_epoch
    assert s.disconnect(old_session,rig.now)
    s.revise(rig.now,source_clock_epoch='fresh-clock')
    assert s.connect('operator','fresh-session',rig.now,authenticated=True)
    rig.dispatcher._session()  # Simulate initialization before replay; no elapsed-time claim.
    before=(s.stop_latched,s.stop_generation,s.operator_enabled,s.calibrated,s.stamp('left'),s.stamp('right'))
    assert rig.send(retired) is None
    assert (s.stop_latched,s.stop_generation,s.operator_enabled,s.calibrated,s.stamp('left'),s.stamp('right'))==before
    assert not s.operator_enabled and not s.calibrated and s.stop_latched is stop_first
    # Current-session stop proves a rejected retired packet did not poison the new stream.
    current=replace(rig.action('stop'),clock_epoch='fresh-clock')
    proof=ClockProof('fresh-clock',0,0,rig.now,rig.now+10_000_000_000,0)
    ack=rig.send(current,proof=proof)
    assert ack.accepted and ack.reason=='stopped'
    assert s.stop_latched and s.stop_generation==before[1]+1


def test_same_session_old_clock_cannot_clear_or_create_stop():
    rig=ActionRig(require_enable=True);rig.stop_ready()
    s=rig.s;s.disconnect(s.session_epoch,rig.now);s.revise(rig.now,source_clock_epoch='fresh-clock')
    assert s.connect('operator','fresh-session',rig.now,authenticated=True)
    rig.dispatcher._session();before=s.stop_generation
    # Current identity with the retired clock tests a separate clock fence.
    forged=rig.action('b',pressed=False,edge_generation=0,edge_source_ns=rig.now)
    ack=rig.send(forged)
    assert not ack.accepted and ack.reason=='clock_epoch'
    assert s.stop_latched and s.stop_generation==before and not s.operator_enabled


def test_stopped_label_does_not_expose_focus_reset_blocker():
    rig=ActionRig(require_enable=True);rig.stop_ready()
    assert rig.s.status_label=='Stopped' and rig.s._reset_gates(rig.now)
    rig.refresh();rig.rest()
    assert rig.state('focus',False).accepted
    assert rig.s.status_label=='Stopped' and not rig.s._reset_gates(rig.now)
    assert rig.s.stop_latched
