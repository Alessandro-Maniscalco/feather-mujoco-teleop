"""Explicit direct-stick input, authority fences, unchanged R3 and legacy mapping."""
from dataclasses import replace
import pytest
from teleop_v2.body_inputs import BodyInputGate,BodyInputPolicy
from test_body_inputs import Rig,control,P,CONTEXT

class Direct(Rig):
    def __init__(self):
        super().__init__();self.g=BodyInputGate(replace(P,binding='direct-stick-r3-robot-relative-v1'),'xr')

def test_no_l3_signed_motion_after_current_neutral_and_neutral_brake():
    r=Direct();r.send(control(y=-1));assert not r.sample().base_active
    r.send(control());r.send(control(y=-1));v=r.sample();assert(v.forward_m_s,v.yaw_rad_s)==(.2,0.)and v.base_active
    r.send(control(x=1,y=1));v=r.sample();assert(v.forward_m_s,v.yaw_rad_s)==(-.2,-.4)
    r.send(control());assert not r.sample().base_active and r.sample().forward_m_s==0
    r.send(control(x=-1));assert r.sample().yaw_rad_s==.4

@pytest.mark.parametrize('l3',[False,True])
def test_click_has_no_direct_base_arming_or_deadman_role(l3):
    r=Direct();r.send(control(y=-1,l3=l3));assert not r.sample().base_active
    r.send(control(l3=l3));r.send(control(y=-1,l3=not l3));assert r.sample().forward_m_s==.2

@pytest.mark.parametrize('change',[('new-session',0,'config','model',0,1),('session',1,'config','model',0,1),('session',0,'new-config','model',0,1),('session',0,'config','new-model',0,1),('session',0,'config','model',1,1),('session',0,'config','model',0,2)])
def test_enable_stop_reset_reconnect_config_and_model_fence_old_deflection(change):
    r=Direct();r.send(control());r.send(control(y=-1));assert r.sample().base_active
    r.context=change;r.send(control(y=-1));assert not r.sample().base_active
    r.send(control());r.send(control(y=-1));assert r.sample().base_active

def test_tracking_loss_and_continuity_change_need_new_centered_sample():
    r=Direct();r.send(control());r.send(control(y=-1));r.ready[0]=False;r.sample();r.ready[0]=True
    r.send(control(y=-1));assert not r.sample().base_active
    r.send(control());r.send(control(y=-1));assert r.sample().base_active
    r.g.sample(r.now,context=r.context,base_ready=True,torso_ready=True,continuity=((1,1),(0,0)))
    r.send(control(y=-1));assert not r.sample().base_active

def test_expiry_brakes_until_new_fresh_sample_in_unchanged_authority():
    r=Direct();r.send(control());r.send(control(y=-1));assert r.sample(199_999_999).base_active
    old=r.g.source;v=r.sample(1);assert not v.base_active and v.forward_m_s==0 and v.source is None
    assert not r.sample(100_000_000).base_active and r.g.source is old
    assert r.send(control(y=-1));v=r.sample();assert v.base_active and v.source is not old
    # The same original expiry rule applies when no intermediate poll sees it.
    r.now+=200_000_000;assert r.send(control(y=-1));assert r.sample().base_active

def test_stale_replay_and_wrong_clock_cannot_arm_or_renew():
    r=Direct();assert not r.send(control(),age=200_000_000);r.send(control(y=-1));assert not r.sample().base_active
    assert not r.send(control(),clock_epoch='wrong');r.send(control(y=-1));assert not r.sample().base_active
    r.send(control());r.send(control(y=-1));old=r.now;assert not r.send(control(),original=old);assert r.sample().base_active

def test_r3_release_neutral_click_and_independent_base_behavior_remain_exact():
    r=Direct();r.send(control(up=-1,r3=True));assert not r.sample().torso_active
    r.send(control());r.send(control(y=-1,up=-1));assert r.sample().base_active and not r.sample().torso_active
    r.send(control(y=-1,up=-1,r3=True));assert r.sample().lift_m_s==.02
    r.send(control(r3=True,up=-1));assert not r.sample().base_active and r.sample().torso_active
    r.send(control());assert not r.sample().torso_active

def test_legacy_policy_default_is_unchanged():
    r=Rig();r.acquire();assert r.sample().base_active;r.send(control(y=-1));assert not r.sample().base_active


class BothDirect(Rig):
    def __init__(self):
        super().__init__();self.g=BodyInputGate(replace(P,binding='direct-stick-robot-relative-v1'),'xr')

@pytest.mark.parametrize('r3',[False,True])
def test_direct_torso_needs_its_own_neutral_and_clicks_are_irrelevant(r3):
    r=BothDirect();r.send(control(up=-1,r3=r3));assert not r.sample().torso_active
    # Left neutral must not arm a deflected right stick.
    r.send(control(y=-1,up=-1,r3=not r3));assert r.sample().base_active and not r.sample().torso_active
    r.send(control(y=-1,right_x=1,r3=r3));assert r.sample().base_active and not r.sample().torso_active
    r.send(control(y=-1,up=-1,r3=not r3));v=r.sample()
    assert v.base_active and v.torso_active and v.lift_m_s==.02
    r.send(control(up=1,r3=r3));v=r.sample()
    assert not v.base_active and v.torso_active and v.lift_m_s==-.02
    r.send(control(y=-1,r3=not r3));v=r.sample()
    assert v.base_active and not v.torso_active and v.lift_m_s==0

@pytest.mark.parametrize('change',[('new-session',0,'config','model',0,1),('session',1,'config','model',0,1),('session',0,'new-config','model',0,1),('session',0,'config','new-model',0,1),('session',0,'config','model',1,1),('session',0,'config','model',0,2)])
def test_direct_torso_authority_generation_fences_old_deflection(change):
    r=BothDirect();r.send(control());r.send(control(y=-1,up=-1));assert r.sample().torso_active
    r.context=change;r.send(control(y=-1,up=-1));v=r.sample();assert not v.base_active and not v.torso_active
    r.send(control(y=-1));r.send(control(y=-1,up=-1));v=r.sample()
    assert not v.base_active and v.torso_active

@pytest.mark.parametrize('channel',[0,1])
def test_direct_sticks_tracking_loss_fences_only_corresponding_arming(channel):
    r=BothDirect();r.send(control());r.send(control(y=-1,up=-1));r.ready[channel]=False;r.sample();r.ready[channel]=True
    r.send(control(y=-1,up=-1));v=r.sample()
    assert (v.base_active,v.torso_active)[channel] is False
    assert (v.base_active,v.torso_active)[1-channel] is True
    r.send(control());r.send(control(y=-1,up=-1));assert r.sample().torso_active
    tokens=((0,0),(1,1))
    r.g.sample(r.now,context=r.context,base_ready=True,torso_ready=True,continuity=tokens)
    # Preserve changed continuity when sending the next sample.
    r.now+=1;r.seq+=1
    from teleop_v2.domain import SourceTime
    source=SourceTime('xr',r.now,r.now,r.now+1_000_000_000)
    r.g.update(control(y=-1,up=-1),source,r.seq,r.now,context=r.context,base_ready=True,torso_ready=True,continuity=tokens)
    v=r.g.sample(r.now,context=r.context,base_ready=True,torso_ready=True,continuity=tokens)
    assert v.base_active and not v.torso_active

@pytest.mark.parametrize('sample_expired',[False,True])
def test_direct_torso_expiry_brakes_but_new_fresh_sample_retains_current_neutral_arming(sample_expired):
    r=BothDirect();r.send(control());r.send(control(y=-1,up=-1))
    assert r.sample(199_999_999).torso_active
    if sample_expired:
        v=r.sample(1);assert not v.base_active and not v.torso_active
    else:r.now+=1
    r.send(control(y=-1,up=-1));v=r.sample();assert v.base_active and v.torso_active
    r.send(control(y=-1));v=r.sample();assert v.base_active and not v.torso_active
    r.send(control(y=-1,up=-1));v=r.sample();assert v.base_active and v.torso_active


def test_stale_or_wrong_clock_neutral_cannot_arm_direct_torso():
    r=BothDirect();assert not r.send(control(),age=200_000_000)
    assert not r.send(control(),clock_epoch='wrong')
    r.send(control(up=-1));assert not r.sample().torso_active


def test_direct_stick_focus_continuity_fences_both_sticks_without_readiness_poll():
    r=BothDirect();r.send(control());r.send(control(y=-1,up=-1));assert r.sample().torso_active
    # A single lost/recovered focus edge is observable even when readiness is
    # true again before the owner next samples.
    r.now+=1;r.seq+=1
    from teleop_v2.domain import SourceTime
    source=SourceTime('xr',r.now,r.now,r.now+1_000_000_000)
    tokens=((2,0),(2,0))
    r.g.update(control(y=-1,up=-1),source,r.seq,r.now,context=r.context,base_ready=True,torso_ready=True,continuity=tokens)
    v=r.g.sample(r.now,context=r.context,base_ready=True,torso_ready=True,continuity=tokens)
    assert not v.base_active and not v.torso_active

@pytest.mark.parametrize('bad',['stale','replay','wrong_clock','expired_proof','old_sequence'])
def test_expired_command_stays_zero_after_invalid_or_nonnew_samples(bad):
    from teleop_v2.domain import SourceTime
    r=BothDirect();r.send(control());r.send(control(y=-1,up=-1));old=r.g.source
    assert not r.sample(200_000_000).torso_active
    if bad=='old_sequence':
        fresh=SourceTime('xr',r.now,r.now,r.now+1_000_000_000,r.now)
        assert not r.g.update(control(y=-1,up=-1),fresh,r.seq,r.now,
            context=r.context,base_ready=True,torso_ready=True)
    else:
        changes={'age':200_000_000}if bad=='stale'else {'original':old.original}if bad=='replay'else {'clock_epoch':'wrong'}if bad=='wrong_clock'else {'proof_expires_ns':r.now-1}
        assert not r.send(control(y=-1,up=-1),**changes)
    v=r.sample();assert not v.base_active and not v.torso_active
    assert (v.forward_m_s,v.yaw_rad_s,v.lift_m_s)==(0,0,0)and r.g.source is old
    assert r.send(control(y=-1,up=-1));v=r.sample();assert v.base_active and v.torso_active


@pytest.mark.parametrize('fence',['readiness','context','continuity','explicit_withdraw'])
def test_real_authority_fence_after_command_expiry_still_requires_new_neutral(fence):
    r=BothDirect();r.send(control());r.send(control(y=-1,up=-1));r.sample(200_000_000)
    if fence=='readiness':
        r.ready=[False,False];r.sample();r.ready=[True,True]
    elif fence=='context':r.context=('new-session',0,'config','model',0,1)
    elif fence=='continuity':
        r.g.sample(r.now,context=r.context,base_ready=True,torso_ready=True,continuity=((1,1),(1,1)))
    else:r.g.withdraw()
    assert r.send(control(y=-1,up=-1));v=r.sample();assert not v.base_active and not v.torso_active
    assert r.send(control());assert r.send(control(y=-1,up=-1))
    v=r.sample();assert v.base_active and v.torso_active


def test_exact_nominal112_113_original_gap_resumes_only_with_new_fresh_source():
    from teleop_v2.domain import SourceTime
    gate=BodyInputGate(replace(P,binding='direct-stick-robot-relative-v1'),'xr')
    old=SourceTime('xr',2443066094477439,2443066107652792,2443067211809983,5290599999)
    new=SourceTime('xr',2443066126680245,2443066139849986,2443067211809983,5322799999)
    context=dict(context=CONTEXT,base_ready=True,torso_ready=True)
    # Establish neutral in this same authority before the genuine deflection.
    neutral=replace(old,earliest_ns=old.earliest_ns-1,latest_ns=old.latest_ns-1,original_ns=old.original-1)
    assert gate.update(control(),neutral,111,2443066237908825,**context)
    assert gate.update(control(y=-.65,up=-.7),old,112,2443066237908826,**context)
    assert gate.sample(2443066237908826,**context).lift_m_s==pytest.approx(.012941176470588234)
    expired=gate.sample(old.earliest_ns+200_000_000,**context)
    assert expired.source is None and expired.lift_m_s==0 and not expired.torso_active
    # No old source renewal: a new ordered original arrives6.600243ms later.
    assert gate.update(control(y=-.65,up=-.7),new,113,2443066301077682,**context)
    resumed=gate.sample(2443066301077682,**context)
    assert resumed.source is new and resumed.torso_active
    assert resumed.lift_m_s==pytest.approx(.012941176470588234)
