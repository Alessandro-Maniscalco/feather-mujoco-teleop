"""Exact ordering from the real50ms lag failure; no plant qualification claim."""
from types import SimpleNamespace
import pytest
import teleop_v2.runtime as module
from test_candidate_runtime import START,rig

@pytest.mark.parametrize('explicit',[False,True])
def test_failed_scene_guard_after_admission_uses_current_owner_time(monkeypatch,explicit):
    r,_=rig();r.candidate_commit_phase='end_of_submission_cycle_v1'
    r.pending={'left':SimpleNamespace(activation_tick=10,result=None)}
    r._poll=lambda:None;r._schedule=lambda now:None
    class Clock:
        now=START
        def read(self):self.now+=1000;return self.now
    clock=Clock();monotonic=clock.read
    monkeypatch.setattr(module.time,'monotonic_ns',monotonic)
    original=r.plant.observe
    r.plant.observe=lambda now_ns=None:original(monotonic()if now_ns is None else now_ns)
    times=[]
    def commit(now,*,clock=None,end_of_cycle=False,**_):
        if end_of_cycle:
            fresh=now if clock is None else clock()
            r.supervisor.tick(fresh);times.append(fresh)
            r.certificate=object();r.validator.drift_valid=lambda *_:False
    r._commit_due=commit
    r.step(START if explicit else None)
    assert len(times)==1 and r.plant.revision==r.physics_steps
    assert not r.supervisor.healthy and r._non_timing_fault
    assert 'scene_or_tracking'in r._guard_latched
    event=next(e for e in r.trace.events if e.get('reason')=='measured_scene_or_tracking_drift')
    assert event['now_ns']>=times[0]
    if explicit:assert event['now_ns']==START+r.period_ns
    else:assert event['now_ns']>times[0]
    assert not r.supervisor.channels['left'].grabbed
