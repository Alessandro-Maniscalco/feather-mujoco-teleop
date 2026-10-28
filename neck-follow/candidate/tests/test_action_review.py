"""Independent action lease/handshake regressions from preserved failures."""
from dataclasses import replace

from teleop_v2.domain import MS
from test_actions import ActionRig


def test_inflight_pre_acquisition_heartbeat_cannot_poison_acknowledged_held_grip():
    r=ActionRig()
    grab=r.wire_grab()
    old_stamp=grab.stamp
    accepted=r.send(grab)
    assert accepted.accepted and accepted.stamp.grab_generation==old_stamp.grab_generation+1
    r.refresh()
    edge=r.states[("grip","left")]
    old=r.action("grip","left",pressed=True,edge_generation=edge[1],edge_source_ns=edge[2])
    rejected=r.send(replace(old,stamp=old_stamp))
    assert not rejected.accepted
    r.refresh()
    current=r.state("grip",True,"left")
    assert current.accepted
    assert r.s.channels["left"].grabbed


def test_rejected_generation_state_cannot_renew_admitted_neutral_lease():
    r=ActionRig()
    original=r.now
    assert r.s.sticks_neutral
    edge=r.states[("neutral","global")]
    for elapsed in (100,199,200,201,400):
        r.refresh(original+elapsed*MS)
        action=r.action("neutral",pressed=True,edge_generation=edge[1],edge_source_ns=edge[2])
        ack=r.send(replace(action,stamp=replace(action.stamp,model_hash="wrong-model")))
        assert not ack.accepted and ack.reason=="action_generation"
        r.dispatcher.tick(r.now)
        assert r.s.sticks_neutral is (elapsed<200)
