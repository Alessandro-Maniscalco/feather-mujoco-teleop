"""Pure owner permission/replay policy using the existing deterministic plant.

These fixtures declare rest; actual braking/rest/rebuild remains a native gate.
"""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import sys,threading

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from session_recovery import SessionRecovery,DataFailure
from test_candidate_runtime import rig,START
from teleop_v2.domain import SourceTime

def fixture():
    r,intent=rig()
    class History:
        def __init__(self):self.resets=0
        def reset(self):self.resets+=1
    r._source_histories={s:History()for s in('left','right')}
    r._reference_paths={'old':object()};r.certificate=object()
    r.validator.static_clearance=lambda q:(True,{})
    r.pending={'old':SimpleNamespace(admission_token=None)}
    gate=SessionRecovery(r,DataFailure('transport',r.supervisor.session_epoch,123,START))
    for ref in r.references.values():ref.mode='hold'
    return r,intent,gate

def acquire(r,gate,ns):
    r._observe(ns)
    return gate.advance_rest(ns)

def ready_to_start(r,gate):
    for i in range(21):value=acquire(r,gate,START+i*10_000_000)
    assert value
    return gate.begin_fresh_session(START+200_000_000)

def endpoints(r):
    event=threading.Event();event.set()
    return (SimpleNamespace(runtime=r,health_fault=None,ready=True,counts={'decoded':2}),
            SimpleNamespace(ready=event,process=SimpleNamespace(exitcode=None),encoder=SimpleNamespace(process=SimpleNamespace(exitcode=None))))

def test_fresh_session_retires_old_work_without_changing_plant_references_or_stop():
    r,intent,g=fixture();old=r.supervisor.session_epoch
    q=r.last_observation.qpos.copy();positions={s:v.state.position.copy()for s,v in r.references.items()}
    assert not r.supervisor.connected and not r.supervisor.healthy and not r.pending
    context=ready_to_start(r,g);assert context['session']!=old
    assert r.supervisor.connected and not r.supervisor.calibrated and not r.supervisor.clock_valid
    assert all(h.resets==1 for h in r._source_histories.values())and not r._reference_paths and r.certificate is None
    np.testing.assert_array_equal(r.last_observation.qpos,q)
    for side in positions:np.testing.assert_array_equal(r.references[side].state.position,positions[side])
    route,view=endpoints(r)
    assert not g.admit_ready(route,view,START+200_000_000)
    r.supervisor.set_health(START+200_000_000,clock_valid=True)
    assert g.admit_ready(route,view,START+200_000_000)
    assert r.supervisor.healthy and not any(c.grabbed for c in r.supervisor.channels.values())
    fresh=SourceTime(r.supervisor.source_clock_epoch,START+200_000_000,START+200_000_000,START+1_000_000_000)
    assert not r.supervisor.submit_intent(replace(intent,source=fresh),START+200_000_000)
    for side in('left','right'):r.supervisor.set_tracking(side,True,START+200_000_000)
    assert r.supervisor.channels['left'].grip_pressed
    assert not r.supervisor.calibrate(g.owner,g.new_session,START+200_000_000)
    r.supervisor.grip('left',False,g.owner,g.new_session,START+200_000_000)
    assert r.supervisor.calibrate(g.owner,g.new_session,START+200_000_000)

def test_rest_boundary_is_exact_and_cached_observations_cannot_complete_it():
    r,_,g=fixture()
    for i in range(20):assert not acquire(r,g,START+i*10_000_000)
    assert not acquire(r,g,START+199_999_999)
    assert g.begin_fresh_session(START+199_999_999)is None
    assert acquire(r,g,START+200_000_000)
    assert g.begin_fresh_session(START+200_000_000)

def test_unobserved_gap_requires_a_new_complete_rest_window():
    r,_,g=fixture();assert not acquire(r,g,START)
    assert not acquire(r,g,START+100_000_000)
    for i in range(1,20):assert not acquire(r,g,START+100_000_000+i*10_000_000)
    assert g.begin_fresh_session(START+290_000_000)is None
    assert acquire(r,g,START+300_000_000)

@pytest.mark.parametrize('problem',['velocity','acceleration','reference','stale'])
def test_nonrest_state_never_becomes_reconnect_permission(problem):
    r,_,g=fixture()
    if problem=='velocity':r.last_observation.arm_velocity[0]=.003
    elif problem=='acceleration':r.last_observation.arm_acceleration[0]=.06
    elif problem=='reference':r.references['left'].mode='braking'
    now=START+100_000_000 if problem=='stale'else START
    assert not g.advance_rest(now)and g.begin_fresh_session(now)is None
    assert not r.supervisor.healthy and r._non_timing_fault

@pytest.mark.parametrize('problem',['measured','scene','timing','profile','gain','model','timeout'])
def test_unrelated_fault_or_context_change_is_never_cleared(problem):
    r,_,g=fixture();ready_to_start(r,g)
    if problem in('measured','scene','timing'):r._guard_latched.add(problem)
    elif problem=='profile':r.profile.raw['identity']='changed'
    elif problem=='gain':r.supervisor.translation_gain=3
    elif problem=='model':r.supervisor.model_hash='changed'
    route,view=endpoints(r);r.supervisor.set_health(START+200_000_000,clock_valid=True)
    now=START+10_000_000_000 if problem=='timeout'else START+200_000_000
    assert not g.admit_ready(route,view,now)
    assert not r.supervisor.healthy and r._non_timing_fault and 'external_health'in r._guard_latched

def test_recovery_never_resets_stop_or_reuses_a_retired_session_callback():
    r,_,g=fixture();r.supervisor.stop_latched=True;generation=r.supervisor.stop_generation
    ready_to_start(r,g);route,view=endpoints(r);r.supervisor.set_health(START+200_000_000,clock_valid=True)
    assert g.admit_ready(route,view,START+200_000_000)
    assert r.supervisor.stop_latched and r.supervisor.stop_generation==generation
    with pytest.raises(ValueError,match='retired_session_callback'):
        SessionRecovery(r,DataFailure('transport',g.failure.session,123,START+200_000_000))
    assert r.supervisor.healthy and not g.advance_rest(START+200_000_000)

def test_data_worker_cannot_execute_owner_permission_transitions():
    r,_,g=fixture();result=[]
    def foreign():
        try:g.advance_rest(START)
        except RuntimeError as e:result.append(str(e))
    worker=threading.Thread(target=foreign);worker.start();worker.join(1)
    assert result==['recovery_executor_owner_only']and not r.supervisor.healthy

def test_arms_at_rest_cannot_reconnect_while_the_enabled_neck_is_moving():
    r,_,g=fixture();head_rest=[False]
    r.neck=SimpleNamespace(at_rest=lambda now:head_rest[0])
    for i in range(31):assert not acquire(r,g,START+i*10_000_000)
    assert g.begin_fresh_session(START+300_000_000)is None
    head_rest[0]=True
    for i in range(31,51):assert not acquire(r,g,START+i*10_000_000)
    assert acquire(r,g,START+510_000_000)
    assert g.begin_fresh_session(START+510_000_000)
