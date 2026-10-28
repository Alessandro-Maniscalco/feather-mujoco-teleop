"""Gravity mapping and original-time authority for the complete-body owner."""
from dataclasses import replace
from types import SimpleNamespace
import math
import numpy as np
import pytest
from teleop_v2.body_head import BodyHead
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.model import PROJECT
from test_domain import Rig


def qx(angle):return(math.sin(angle/2),0.,0.,math.cos(angle/2))
def qy(angle):return(0.,math.sin(angle/2),0.,math.cos(angle/2))


def make():
    r=Rig();p=BodyMotionProfile.load(PROJECT/'profiles/body-motion-rounded-interval-prospective.json')
    head=BodyHead(r.s,p,lambda:np.array([.1,math.radians(78)]))
    def sample(q):
        r.refresh();a=SimpleNamespace(stamp=head.stamp(),head_orientation=q)
        assert head.accept(a,r.time(epoch='xr'),r.frame,r.now)
        return head.latest.target
    return r,head,sample


def test_down_enable_mapping_retains_gravity_and_near_vertical_heading():
    r,h,sample=make()
    assert sample(qx(-1.2))==pytest.approx([.1,1.2])
    assert sample(qx(-math.pi/2))[0]==pytest.approx(.1)
    assert sample(qx(0))==pytest.approx([.1,0])
    assert sample(qx(.2))==pytest.approx([.1,-.2])


def test_stop_cannot_admit_head_motion_and_fresh_reset_keeps_heading():
    r,h,sample=make();sample(qy(.3));before=sample(qy(.5));old=h.latest
    assert r.s.stop('stop','operator',r.s.session_epoch,r.now)
    r.refresh();action=SimpleNamespace(stamp=h.stamp(),head_orientation=qy(.5))
    assert not h.accept(action,r.time(epoch='xr'),r.frame,r.now)
    assert h.latest is old and not h.available(old,r.now)
    # Protocol reset itself is covered separately; emulate its resulting state.
    r.s.stop_latched=False;h.withdraw()
    assert sample(qy(.5))==pytest.approx(before)


@pytest.mark.parametrize('loss',['enabled','focus','clock','health','feedback','video','stamp','old_source'])
def test_lost_authority_or_stale_evidence_cannot_replace_the_last_head_intent(loss):
    r,h,sample=make();sample(qx(-1));old=h.latest;r.refresh()
    action=SimpleNamespace(stamp=h.stamp(),head_orientation=qx(0));source=r.time(epoch='xr');frame=r.frame
    if loss=='enabled':r.s.operator_enabled=False
    elif loss=='focus':r.s.focused=False
    elif loss=='clock':r.s.clock_valid=False
    elif loss=='health':r.s.healthy=False
    elif loss=='feedback':r.s.channels['left'].observation=None
    elif loss=='video':frame=replace(frame,valid_until_ns=frame.presented_ns)
    elif loss=='stamp':action.stamp=replace(action.stamp,calibration_revision=99)
    elif loss=='old_source':source=old.source
    assert not h.accept(action,source,frame,r.now)
    assert h.latest is old
