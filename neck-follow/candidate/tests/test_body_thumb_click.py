"""Natural pre-click thumb deflection preserves one fresh released-neutral observation."""
import pytest
from test_body_inputs import Rig, control

@pytest.mark.parametrize('channel',[0,1])
def test_neutral_then_unpressed_deflection_then_click_activates_independently(channel):
    r=Rig();r.send(control())
    for _ in range(4):r.send(control(y=-.7 if channel==0 else 0,up=-.6 if channel==1 else 0))
    r.send(control(y=-.7 if channel==0 else 0,up=-.6 if channel==1 else 0,l3=channel==0,r3=channel==1))
    v=r.sample();assert (v.base_active,v.torso_active)[channel]
    assert not (v.base_active,v.torso_active)[1-channel]
    assert (v.forward_m_s,v.lift_m_s)[channel]>0

@pytest.mark.parametrize('channel',[0,1])
def test_deflected_release_after_active_click_consumes_old_neutral(channel):
    r=Rig();r.acquire()
    r.send(control(y=-1,up=-1,l3=channel!=0,r3=channel!=1))
    for _ in range(3):r.send(control(y=-1,up=-1,l3=True,r3=True))
    v=r.sample();assert not (v.base_active,v.torso_active)[channel]
    assert (v.base_active,v.torso_active)[1-channel]

@pytest.mark.parametrize('channel',[0,1])
def test_neutral_evidence_is_withdrawn_by_tracking_loss_before_click(channel):
    r=Rig();r.send(control());r.send(control(y=-1,up=-1))
    r.ready[channel]=False;r.sample();r.ready[channel]=True
    r.send(control(y=-1,up=-1,l3=True,r3=True));v=r.sample()
    assert not (v.base_active,v.torso_active)[channel]
    assert (v.base_active,v.torso_active)[1-channel]

@pytest.mark.parametrize('replacement',[('new-session',0,'config','model',0,1),('session',1,'config','model',0,1)])
def test_session_or_stop_generation_loss_before_click_does_not_rearm(replacement):
    r=Rig();r.send(control());r.send(control(y=-1,up=-1));r.context=replacement
    r.send(control(y=-1,up=-1,l3=True,r3=True));assert not r.sample().base_active and not r.sample().torso_active

def test_deflection_without_neutral_never_acquires_from_repeated_or_held_clicks():
    r=Rig();r.send(control(y=-1,up=-1))
    for _ in range(5):r.send(control(y=-1,up=-1,l3=True,r3=True))
    assert not r.sample().base_active and not r.sample().torso_active

def test_neutral_release_latch_does_not_renew_original_source_expiry():
    r=Rig();r.send(control());r.send(control(y=-1,up=-1));r.send(control(y=-1,up=-1,l3=True,r3=True))
    assert r.sample(199_999_999).base_active
    assert not r.sample(1).base_active and not r.sample().torso_active
