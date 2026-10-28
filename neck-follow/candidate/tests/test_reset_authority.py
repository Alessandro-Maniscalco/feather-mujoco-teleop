"""Explicit Enable reset fences teleop authority; virtual observations, no plant."""
from dataclasses import replace
import pytest
from test_actions import ActionRig
from teleop_v2.domain import MS


def stopped(enabled=True,require_enable=True):
    r=ActionRig(require_enable=require_enable)
    if require_enable and enabled:
        assert r.s.enable_operation("operator",r.s.session_epoch,r.now,support_enabled=True)
        assert r.s.calibrate("operator",r.s.session_epoch,r.now)
    r.stop_ready()
    return r


@pytest.mark.parametrize("enabled",[False,True])
def test_accepted_explicit_reset_requires_separate_enable_and_calibration(enabled):
    r=stopped(enabled)
    before=r.s.calibration_revision
    # Supported Stop does not imply Disable or motor-off.
    assert r.s.operator_enabled is enabled
    ack,_=r.hold()
    assert ack.accepted and ack.reason=="reset_acknowledged"
    assert not r.s.stop_latched and not r.s.operator_enabled and not r.s.calibrated
    assert r.s.calibration_revision==before+1
    assert ack.stamp.calibration_revision==r.s.calibration_revision
    assert all(not c.grabbed and c.latest is None and c.anchor is None for c in r.s.channels.values())
    assert r.s._common_reason()=="teleop_disabled"
    # Even a fresh mapping cannot bypass the distinct Enable gate.
    r.refresh();r.rest();r.heartbeat_inputs()
    assert r.s.calibrate("operator",r.s.session_epoch,r.now)
    assert r.s._common_reason()=="teleop_disabled"
    assert r.s.enable_operation("operator",r.s.session_epoch,r.now,support_enabled=True)
    assert r.s.operator_enabled and not r.s.calibrated
    assert r.s.calibrate("operator",r.s.session_epoch,r.now)
    assert r.s._common_reason() is None


def test_legacy_reset_retains_existing_calibration_and_enable_contract():
    r=stopped(require_enable=False);before=r.s.calibration_revision
    assert r.hold()[0].reason=="reset_acknowledged"
    assert r.s.operator_enabled and r.s.calibrated and not r.s.stop_latched
    assert r.s.calibration_revision==before


@pytest.mark.parametrize("fault",["neutral","grip","tracking","focus","health","short_hold"])
def test_rejected_reset_never_changes_existing_enable_calibration(fault):
    r=stopped();before=r.s.calibration_revision
    if fault=="neutral":r.state("neutral",False)
    elif fault=="grip":r.state("grip",True,"left")
    elif fault=="tracking":r.state("tracking",False,"left")
    elif fault=="focus":r.state("focus",False)
    elif fault=="health":r.s.set_health(r.now,healthy=False)
    # Test invalid gates without ActionRig.hold renewing the mutated state.
    if fault=="short_hold":ack=r.hold(1_900*MS)[0]
    else:
        ack=r.state("b",True)
        r.refresh(r.now+2_100*MS);r.rest()
        ack=r.state("b",False)
    assert ack.reason!="reset_acknowledged" and r.s.stop_latched
    assert r.s.operator_enabled and r.s.calibrated and r.s.calibration_revision==before


def test_pre_reset_calibration_packet_cannot_restore_authority_after_reset():
    r=stopped();old=r.action("calibrate")
    assert r.hold()[0].reason=="reset_acknowledged"
    # Re-date only this adversarial packet to isolate generation rejection.
    forged=replace(old,source_time_ns=r.now,sequence=old.sequence+1)
    ack=r.send(forged)
    assert not ack.accepted and ack.reason=="action_generation"
    assert not r.s.operator_enabled and not r.s.calibrated

@pytest.mark.parametrize("kind",["head","body"])
def test_even_fresh_head_and_body_packets_cannot_bypass_post_reset_enable(kind):
    from teleop_v2.actions import WirePresentation
    from teleop_v2.body_inputs import BodyControls
    r=stopped();calls=[]
    r.dispatcher.head_handler=lambda *args:calls.append(args) or True
    r.dispatcher.body_handler=lambda *args:calls.append(args) or True
    assert r.hold()[0].reason=="reset_acknowledged"
    r.refresh();r.rest();r.heartbeat_inputs()
    kw=dict(presented_frame=WirePresentation(r.ref,r.frame.presented_ns,r.frame.valid_until_ns))
    if kind=="head":kw["head_orientation"]=(0.,0.,0.,1.)
    else:kw["body_controls"]=BodyControls((0.,-.85),(0.,-.85),False,True)
    ack=r.send(r.action(kind,**kw))
    assert not ack.accepted and ack.reason==kind+"_authority_unavailable" and not calls


def test_held_y_original_edge_cannot_enable_after_reset_but_fresh_release_press_can():
    r=stopped();calls=[]
    def enable(request,now):
        calls.append(request)
        return r.s.enable_operation("operator",r.s.session_epoch,now,support_enabled=True)
    r.dispatcher.operation_handler=enable
    r.state("y",True)
    assert r.hold()[0].reason=="reset_acknowledged"
    r.refresh();r.rest();r.heartbeat_inputs()
    r.state("y",True)
    assert not r.s.operator_enabled and not calls
    r.refresh();r.rest();r.heartbeat_inputs();r.state("y",False)
    r.refresh();r.rest();r.heartbeat_inputs()
    assert r.state("y",True).reason=="enable_acknowledged"
    assert r.s.operator_enabled and not r.s.calibrated and len(calls)==1
