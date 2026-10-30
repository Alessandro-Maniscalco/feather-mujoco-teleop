"""An earlier held-Y edge cannot authorize recovery after input loss."""
import time
import pytest
from collision import CollisionResult
from test_runtime import rig  # noqa: F401
from teleop_v2.actions import DirectSelectionWitness

HAZARD=CollisionResult(False,'collision_threshold','measured',(1,2),-.001)

def direct_left(rt,f):
    assert f.state('grip',True,'left').accepted
    edge=f.states[('grip','left')]
    point=rt.last_observation.wrists['left'][0]
    return f.action('begin_grab','left',presented_frame=f.shown(),
        selection=DirectSelectionWitness(edge[1],edge[2],tuple(point)))

@pytest.mark.parametrize('loss',['focus','tracking','health','clock'])
def test_pregrab_loss_cannot_reuse_held_y(rig,monkeypatch,loss):
    rt,f=rig
    assert f.state('y',True).accepted
    old=f.states[('y','global')]
    revision=rt.supervisor.input_loss_revision
    if loss in ('focus','tracking'):
        channel='left' if loss=='tracking' else 'global'
        assert f.state(loss,False,channel).accepted
        assert f.state(loss,True,channel).accepted
    else:
        key='healthy' if loss=='health' else 'clock_valid'
        rt.supervisor.set_health(time.monotonic_ns(),**{key:False})
        rt.supervisor.set_health(time.monotonic_ns(),**{key:True})
    assert rt.supervisor.input_loss_revision>revision
    f.health();assert f.state('y',True).accepted
    assert f.states[('y','global')]==old
    rejected=direct_left(rt,f)
    assert not rejected.accepted
    assert not rt.collision_recovery and not rt.supervisor.channels['left'].grabbed
    assert f.state('release',False,'left').accepted
    monkeypatch.setattr(rt,'_collision_check',lambda reference=None:HAZARD)
    rt._collision_hold(HAZARD,time.monotonic_ns())
    f.health();assert f.state('y',False).accepted
    assert f.state('y',True).accepted
    recovered=direct_left(rt,f)
    assert recovered.accepted and recovered.reason=='recovery_grab_acknowledged'
    assert rt.collision_recovery


def test_fresh_grip_rises_do_not_require_another_y_press(rig):
    rt,f=rig
    assert f.state('y',True).accepted
    old=f.states[('y','global')]
    s=rt.supervisor
    revision=s.input_loss_revision
    assert f.state('grip',True,'left').accepted
    assert f.state('release',False,'left').accepted
    assert f.state('grip',True,'left').accepted
    assert f.state('grip',True,'right').accepted
    assert s.input_loss_revision==revision+3
    assert f.states[('y','global')]==old
    edge=f.states[('grip','left')]
    point=rt.last_observation.wrists['left'][0]
    accepted=f.action('begin_grab','left',presented_frame=f.shown(),
        selection=DirectSelectionWitness(edge[1],edge[2],tuple(point)))
    assert accepted.accepted and accepted.reason=='recovery_grab_acknowledged'
    assert rt.collision_recovery
