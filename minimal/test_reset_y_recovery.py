"""Owner-level Stop/reset/session recovery must use a fresh Y release/press."""
import time
import pytest
from collision import CollisionResult
from test_runtime import rig  # noqa: F401
from teleop_v2.actions import DirectSelectionWitness

HAZARD=CollisionResult(False,'collision_threshold','measured',(1,2),-.001)

def cycle(rt,f,held_b=False):
    started=time.monotonic();f.health()
    if held_b:f.state('b',True)
    rt.step();time.sleep(max(0,.04-(time.monotonic()-started)))

def direct_left(rt,f):
    assert f.state('grip',True,'left').accepted
    edge=f.states[('grip','left')]
    point=rt.last_observation.wrists['left'][0]
    return f.action('begin_grab','left',presented_frame=f.shown(),
        selection=DirectSelectionWitness(edge[1],edge[2],tuple(point)))

def reset_stop(rt,f):
    limit=time.monotonic()+2
    while not rt.at_rest(time.monotonic_ns()) and time.monotonic()<limit:cycle(rt,f)
    assert rt.at_rest(time.monotonic_ns()) and not rt.faults
    assert f.state('b',False).accepted
    cycle(rt,f);press=f.state('b',True)
    assert press.accepted and rt.supervisor._gesture_start is not None
    limit=time.monotonic()+2.05
    while time.monotonic()<limit:cycle(rt,f,True)
    f.health();ack=f.state('b',False)
    assert ack.accepted and ack.reason=='reset_acknowledged'
    assert not rt.supervisor.stop_latched and not rt.supervisor.operator_enabled
    assert not rt.supervisor.calibrated

@pytest.mark.parametrize('pressed_before_stop',[False,True])
def test_held_y_during_or_before_stop_cannot_recover_after_reset(rig,monkeypatch,pressed_before_stop):
    rt,f=rig
    if pressed_before_stop:assert f.state('y',True).accepted
    assert f.state('b',True).reason=='stopped'
    if not pressed_before_stop:
        f.health();f.state('y',True)
    old=f.states[('y','global')]
    reset_stop(rt,f)
    f.health();f.state('y',True)
    assert f.states[('y','global')]==old
    rejected=direct_left(rt,f)
    assert not rejected.accepted
    assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
    assert not rt.collision_recovery and not rt.supervisor.channels['left'].grabbed
    # A genuinely new release/press permits the existing held-Y/grab recovery.
    assert f.state('release',False,'left').accepted
    monkeypatch.setattr(rt,'_collision_check',lambda reference=None:HAZARD)
    rt._collision_hold(HAZARD,time.monotonic_ns())
    f.health();assert f.state('y',False).accepted
    assert f.state('y',True).accepted
    recovered=direct_left(rt,f)
    assert recovered.accepted and recovered.reason=='recovery_grab_acknowledged'
    assert rt.collision_recovery and rt.supervisor.operator_enabled


def test_same_held_y_cannot_recover_in_fresh_session(rig,monkeypatch):
    rt,f=rig;assert f.state('y',True).accepted
    old_edge=f.states[('y','global')]
    s=rt.supervisor
    assert s.disconnect(s.session_epoch,time.monotonic_ns())
    assert s.connect('operator','replacement-session',time.monotonic_ns(),authenticated=True)
    f.health();f.state('y',True)
    assert f.states[('y','global')]==old_edge
    rejected=direct_left(rt,f)
    assert not rejected.accepted
    assert not s.operator_enabled and not s.calibrated and not rt.collision_recovery
    assert f.state('release',False,'left').accepted
    monkeypatch.setattr(rt,'_collision_check',lambda reference=None:HAZARD)
    rt._collision_hold(HAZARD,time.monotonic_ns())
    f.health();assert f.state('y',False).accepted
    assert f.state('y',True).accepted
    recovered=direct_left(rt,f)
    assert recovered.accepted and recovered.reason=='recovery_grab_acknowledged'


def test_same_held_y_cannot_recover_after_scene_revision(rig,monkeypatch):
    rt,f=rig
    assert f.state('y',True).accepted
    old_edge=f.states[('y','global')]
    s=rt.supervisor
    s.revise(time.monotonic_ns(),scene_revision=s.scene_revision+1)
    assert not s.operator_enabled and not s.calibrated
    f.health();f.state('y',True)
    assert f.states[('y','global')]==old_edge
    rejected=direct_left(rt,f)
    assert not rejected.accepted
    assert not s.operator_enabled and not s.calibrated and not rt.collision_recovery
    assert f.state('release',False,'left').accepted
    monkeypatch.setattr(rt,'_collision_check',lambda reference=None:HAZARD)
    rt._collision_hold(HAZARD,time.monotonic_ns())
    f.health();assert f.state('y',False).accepted
    assert f.state('y',True).accepted
    recovered=direct_left(rt,f)
    assert recovered.accepted and recovered.reason=='recovery_grab_acknowledged'
