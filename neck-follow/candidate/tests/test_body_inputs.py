"""Real-size signed body intent, clutch continuity and original-clock expiry."""
from dataclasses import replace
import math
import pytest
from teleop_v2.body_inputs import BodyControls,BodyInputPolicy,BodyInputGate
from teleop_v2.domain import SourceTime

P=BodyInputPolicy(.2,.4,.02);CONTEXT=('session',0,'config','model',0,1)


def control(x=0.,y=0.,up=0.,l3=False,r3=False,right_x=0.):
    return BodyControls((x,y),(right_x,up),l3,r3)


class Rig:
    def __init__(self):
        self.g=BodyInputGate(P,'xr');self.now=1_000_000_000;self.seq=0
        self.context=CONTEXT;self.ready=[True,True]
    def send(self,c,age=0,original=None,**changes):
        self.now+=10_000_000;self.seq+=1
        source=SourceTime('xr',self.now-age,self.now-age,self.now+1_000_000_000,
                          self.now if original is None else original)
        return self.g.update(c,replace(source,**changes),self.seq,self.now,
            context=self.context,base_ready=self.ready[0],torso_ready=self.ready[1])
    def sample(self,delay=0):
        self.now+=delay
        return self.g.sample(self.now,context=self.context,
            base_ready=self.ready[0],torso_ready=self.ready[1])
    def acquire(self):
        assert self.send(control());assert self.send(control(y=-1,up=-1,l3=True,r3=True))


def test_approved_signed_full_size_controls_and_unassigned_axes():
    r=Rig();r.acquire();v=r.sample()
    assert (v.forward_m_s,v.lift_m_s)==(.2,.02) and v.base_active and v.torso_active
    r.send(control(x=1,y=1,up=1,l3=True,r3=True,right_x=1));v=r.sample()
    assert (v.forward_m_s,v.yaw_rad_s,v.lift_m_s)==(-.2,-.4,-.02)
    assert v.source.original==r.now and v.sequence==r.seq
    r.send(control(l3=True,r3=True,right_x=1));v=r.sample()
    assert (v.forward_m_s,v.yaw_rad_s,v.lift_m_s)==(0,0,0)


def test_held_startup_input_needs_neutral_release_then_fresh_press():
    r=Rig();r.send(control(y=-1,up=-1,l3=True,r3=True));assert not r.sample().base_active
    r.send(control(y=-1,up=-1));r.send(control(y=-1,up=-1,l3=True,r3=True))
    assert not r.sample().base_active and not r.sample().torso_active
    r.acquire();assert r.sample().forward_m_s==.2


def test_deadman_modifier_release_are_independent_and_regrab_requires_neutral():
    r=Rig();r.acquire();r.send(control(y=-1,up=-1,r3=True))
    assert r.sample().forward_m_s==0 and r.sample().lift_m_s==.02
    r.send(control(y=-1,up=-1,l3=True,r3=True));assert not r.sample().base_active
    r.send(control(up=-1,r3=True));r.send(control(y=-1,up=-1,l3=True,r3=True))
    assert r.sample().base_active
    r.send(control(y=-1,l3=True));assert not r.sample().torso_active and r.sample().base_active


@pytest.mark.parametrize('channel',[0,1])
def test_tracking_or_authority_loss_requires_fresh_release_even_after_recovery(channel):
    r=Rig();r.acquire();r.ready[channel]=False;r.sample();r.ready[channel]=True
    r.send(control(y=-1,up=-1,l3=True,r3=True));v=r.sample()
    assert (v.base_active,v.torso_active)[channel] is False
    assert (v.base_active,v.torso_active)[1-channel] is True
    r.acquire();assert r.sample().base_active and r.sample().torso_active


@pytest.mark.parametrize('change',[('new-session',0,'config','model',0,1),
    ('session',1,'config','model',0,1),('session',0,'new-config','model',0,1),
    ('session',0,'config','new-model',0,1),('session',0,'config','model',1,1),
    ('session',0,'config','model',0,2)])
def test_generation_change_cannot_replay_held_deadman(change):
    r=Rig();r.acquire();r.context=change
    r.send(control(y=-1,up=-1,l3=True,r3=True));assert not r.sample().base_active
    r.acquire();assert r.sample().base_active


def test_original_uncertainty_and_expiry_not_receipt_or_other_traffic():
    r=Rig();r.acquire()
    assert r.sample(199_999_999).base_active
    assert not r.sample(1).base_active
    # A new acquired current held sample in the same healthy session may renew.
    assert r.send(control(y=-1,up=-1,l3=True,r3=True));assert r.sample().base_active
    assert not r.send(control(),age=200_000_000)
    assert r.sample().base_active  # Rejected stale release does not replace source.
    assert not r.sample(200_000_000).base_active


def test_clock_proof_expiry_and_reorder_cannot_renew():
    r=Rig();r.acquire();original=r.now
    assert not r.send(control(y=-1,l3=True),original=original-1)
    assert r.sample().source.original==original
    assert not r.send(control(),clock_epoch='wrong')
    assert not r.send(control(),proof_expires_ns=r.now-1)
    with pytest.raises(ValueError):r.g.sample(r.now-1,context=r.context,base_ready=True,torso_ready=True)


@pytest.mark.parametrize('value',[float('nan'),float('inf'),-1.01,1.01,True,'1'])
def test_malformed_axis_cannot_become_neutral_or_motion(value):
    with pytest.raises(ValueError):control(x=value)


@pytest.mark.parametrize('value',[.0,.1,.15,-.15])
def test_deadzone_is_zero_without_step_at_edge(value):
    assert P.scale(value)==0
    assert 0<P.scale(.150001)<.00001


@pytest.mark.parametrize('field,value',[('forward_m_s',0),('yaw_rad_s',float('nan')),
    ('lift_m_s',True),('deadzone',1),('binding','direct-torso')])
def test_invalid_policy_rejects(field,value):
    with pytest.raises(ValueError):replace(P,**{field:value})
