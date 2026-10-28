"""Production head target admission math; virtual state, no headset/plant claim."""
from types import SimpleNamespace
from dataclasses import replace
import math
import numpy as np
import pytest
from teleop_v2.head_follow import HeadCoordinator
from teleop_v2.neck_geometry import NeckPolicy
from teleop_v2.model import PROJECT,SimulationProfile
from test_domain import Rig


def qx(t):return (math.sin(t/2),0.,0.,math.cos(t/2))
def qy(t):return (0.,math.sin(t/2),0.,math.cos(t/2))


@pytest.fixture
def rig():
    r=Rig();h=HeadCoordinator.__new__(HeadCoordinator)
    h.runtime=SimpleNamespace(supervisor=r.s,last_observation=SimpleNamespace(qpos=np.array([.1,math.radians(78)])))
    h.geometry=SimpleNamespace(qids=np.array([0,1]))
    h.profile=NeckPolicy.from_profile(SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json')).profile
    h.reference=SimpleNamespace(mode='hold');h.latest=h.anchor=h.fence=h.pending=h.anchor_context=None
    h.stats=dict(inputs=0,brakes=0)
    def sample(q):
        r.refresh();action=SimpleNamespace(stamp=h.stamp(),head_orientation=q)
        assert h.accept(action,r.time(epoch='xr'),r.frame,r.now)
        return h.latest['target']
    return r,h,sample


def test_look_down_enable_keeps_down_pitch_and_level_means_forward(rig):
    r,h,sample=rig
    assert sample(qx(-1.2))==pytest.approx([.1,1.2])
    assert sample(qx(0.))==pytest.approx([.1,0.])
    assert sample(qx(.2))==pytest.approx([.1,-.2])


def test_vertical_first_input_does_not_fault_or_calibrate_down_to_forward(rig):
    r,h,sample=rig;target=sample(qx(-math.pi/2))
    assert target[0]==pytest.approx(.1)
    assert target[1]==pytest.approx(h.profile.upper[1]-h.profile.tracking_error)
    assert sample(qx(0))==pytest.approx([.1,0.])


def test_yaw_direction_and_reference_survive_stop_fence_without_pitch_rezero(rig):
    r,h,sample=rig;sample(qy(.3))
    assert sample(qy(.5))==pytest.approx([.3,0])
    assert r.s.stop('stop','operator',r.s.session_epoch,r.now)
    assert sample(qy(.5))==pytest.approx([.3,0])
    assert not h.available(h.latest,r.now)  # Numerical target grants no Stop bypass.


def test_pure_roll_does_not_rotate_neck_or_rezero_park_pitch(rig):
    r,h,sample=rig;sample(qx(0))
    assert sample((0,0,math.sin(.4),math.cos(.4)))==pytest.approx([.1,0])


def test_old_original_source_or_generation_cannot_replace_current_head_target(rig):
    r,h,sample=rig;sample(qx(-1.2));old=h.latest
    action=SimpleNamespace(stamp=h.stamp(),head_orientation=qx(0))
    assert not h.accept(action,old['source'],r.frame,r.now)
    action.stamp=replace(h.stamp(),calibration_revision=h.stamp().calibration_revision+1)
    assert not h.accept(action,r.time(epoch='xr'),r.frame,r.now)
    assert h.latest is old
