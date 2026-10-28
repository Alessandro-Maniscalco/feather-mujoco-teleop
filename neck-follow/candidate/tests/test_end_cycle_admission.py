"""Admission at the reached prediction boundary, with original authority fences."""
from dataclasses import replace

import numpy as np
import pytest

from teleop_v2.domain import INFLIGHT_POLICY, SourceTime
from teleop_v2.motion import JointState
from test_candidate_runtime import START, due, rig


def candidate():
    r, intent = rig(candidate_admission_policy=INFLIGHT_POLICY)
    r.period_ns = 30_000_000
    r.candidate_commit_phase = "end_of_submission_cycle_v1"
    due(r, intent, .15)
    p = r.pending['left']
    p.activation_tick, p.activation_ns = 1, START + r.period_ns
    p.context_token = 'context'
    p.result.payload.update(context_token=p.context_token,
        origin=p.result.payload['path'].sample(0.),other_origin=r.references['right'].state)
    p.admission_token = r.supervisor.register_submitted_candidate(
        p.identity, intent, 1, p.activation_ns, p.activation_ns+r.period_ns,
        p.coupled_revision, 'context', START)
    return r, intent, p


def test_archived_cadence_mechanism_next_cycle_can_lose40ms_admission():
    r, intent, p = candidate()
    # The old boundary cannot admit a completed result during this cycle.
    r._commit_due(START+20_000_000)
    assert r.stats['commits'] == 0 and r.pending['left'] is p
    fresh = replace(intent, sequence=3, source=SourceTime(
        'local-monotonic', START+50_000_000, START+50_000_000, START+1_000_000_000))
    assert r.supervisor.submit_intent(fresh, START+50_000_000)
    r.tick_index = 1
    r._commit_due(START+50_000_000)
    assert r.stats['commits'] == 0
    assert r.supervisor.events[-1].reason == 'candidate_source_lag'


def test_end_boundary_admits_reached_origin_without_renewing_source():
    r, intent, p = candidate()
    r._commit_due(START+20_000_000, end_of_cycle=True)
    assert r.stats['commits'] == 1 and not r.pending
    assert r.tick_index == 0
    assert r.committed_sources['left'] is intent.source
    assert r.references['left'].deadline_ns <= intent.source.earliest_ns+200_000_000
    assert r.supervisor._submitted_candidate is None


@pytest.mark.parametrize('fence', ['not_ready','late_worker','expired_source',
    'own_origin','other_origin','collision_drift','stop','release','coupled','lag'])
def test_end_boundary_keeps_existing_rejection_fences(fence):
    r, intent, p = candidate()
    now = START+20_000_000
    if fence == 'not_ready': p.result = None
    elif fence == 'late_worker': p.result.finished_ns = p.activation_ns
    elif fence == 'expired_source': now = START+200_000_000
    elif fence in ('own_origin','other_origin'):
        r.references['left' if fence=='own_origin' else 'right'].state = JointState.create(np.full(7,.001))
    elif fence == 'collision_drift': r.validator.drift_valid = lambda *_:False
    elif fence == 'stop': r.supervisor.stop('test-stop','operator','session',now)
    elif fence == 'release': r.supervisor.grip('left',False,'operator','session',now)
    elif fence == 'coupled': r.supervisor._brake('right','test',now,invalidate=False)
    else:
        now = START+50_000_000
        fresh=replace(intent,sequence=3,source=SourceTime('local-monotonic',now,now,START+1_000_000_000))
        assert r.supervisor.submit_intent(fresh,now)
    r._commit_due(now,end_of_cycle=True)
    assert r.stats['commits'] == 0 and not r.pending


def test_end_boundary_does_not_admit_a_later_prediction_tick():
    r, _, p = candidate()
    p.activation_tick = 2
    r._commit_due(START+20_000_000,end_of_cycle=True)
    assert r.stats['commits'] == 0 and r.pending['left'] is p


@pytest.mark.parametrize('selected', [False,True])
def test_complete_cycle_admits_only_after_all_predicted_physics_steps(selected):
    r, intent = rig()
    r.candidate_commit_phase = 'end_of_submission_cycle_v1' if selected else 'next_cycle_v1'
    due(r,intent,.15)
    p=r.pending['left'];p.activation_tick=1;p.activation_ns=START+r.period_ns
    r._poll=lambda:None
    seen=[]
    def step(reference):
        seen.append(r.stats['commits'])
        r.plant.revision += 1
        return r.plant.observe()
    r.plant.step=step
    r.step(START)
    assert seen == [0]*r.physics_steps
    assert r.tick_index == 1
    assert r.stats['commits'] == int(selected)
    assert bool(r.pending) == (not selected)


def test_not_ready_at_early_boundary_retains_original_next_cycle_deadline():
    r,intent=rig()
    r.candidate_commit_phase='end_of_submission_cycle_v1'
    due(r,intent,.15)
    p=r.pending['left'];p.activation_tick=1;p.activation_ns=START+r.period_ns
    result=p.result;p.result=None
    r._poll=lambda:None
    r.step(START)
    assert r.pending['left'] is p and r.stats['commits']==0
    # No waiting or redated deadline. A result can still use its original slot.
    assert p.activation_ns==START+r.period_ns
    p.result=result
    r.step(START+r.period_ns)
    assert r.stats['commits']==1 and not r.pending


@pytest.mark.parametrize('value',[None,False,1,'typo',{},[]])
def test_profile_rejects_unknown_commit_phase(tmp_path,value):
    import json
    from teleop_v2.model import SimulationProfile
    raw=dict(SimulationProfile.load().raw,candidate_commit_phase=value)
    path=tmp_path/'profile.json';path.write_text(json.dumps(raw))
    with pytest.raises(ValueError):SimulationProfile.load(path)


@pytest.mark.parametrize('lead,planning',[(2,'serialized_fair_v1'),(1,'independent_latest')])
def test_end_boundary_schedule_mismatch_rejects_before_plant_creation(monkeypatch,lead,planning):
    import teleop_v2.runtime as module
    from teleop_v2.model import SimulationProfile
    profile=SimulationProfile(dict(SimulationProfile.load().raw,candidate_commit_phase='end_of_submission_cycle_v1'))
    monkeypatch.setattr(SimulationProfile,'load',lambda *_:profile)
    def forbidden(*_args,**_kwargs):raise AssertionError('plant/model constructed before schedule validation')
    monkeypatch.setattr(module,'RobotModel',forbidden)
    with pytest.raises(ValueError,match='End-cycle admission'):
        module.SimulationRuntime(activation_lead_ticks=lead,planning_policy=planning)


@pytest.mark.parametrize('offset',[0,-.001,.01,.02,float('nan'),float('inf'),True,'0.005'])
def test_paced_admission_offset_is_strictly_inside_period(tmp_path,offset):
    import json
    from teleop_v2.model import SimulationProfile
    raw=dict(SimulationProfile.load().raw,candidate_commit_phase='end_of_submission_cycle_v1',
        candidate_commit_offset_s=offset)
    path=tmp_path/'profile.json';path.write_text(json.dumps(raw))
    with pytest.raises(ValueError):SimulationProfile.load(path)


@pytest.mark.parametrize('explicit',[True,False])
@pytest.mark.parametrize('already_past',[True,False])
def test_pacing_uses_owner_start_and_never_waits_for_worker(monkeypatch,explicit,already_past):
    import teleop_v2.runtime as module
    r,intent=rig()
    r.candidate_commit_phase='end_of_submission_cycle_v1';r.candidate_commit_offset_ns=8_000_000
    due(r,intent,.15)
    p=r.pending['left'];p.activation_tick=1;p.activation_ns=START+r.period_ns;p.result=None
    r._poll=lambda:None
    clock=[START];sleeps=[]
    monkeypatch.setattr(module.time,'monotonic_ns',lambda:clock[0])
    def sleep(seconds):
        sleeps.append(seconds);clock[0]+=round(seconds*1e9)
    monkeypatch.setattr(module.time,'sleep',sleep)
    def step(_reference):
        r.plant.revision+=1
        if already_past:clock[0]+=2_000_000
        return r.plant.observe(clock[0])
    r.plant.step=step
    r.step(START if explicit else None)
    assert len(sleeps)==int(not explicit and not already_past)
    if sleeps:assert sleeps==[.008]
    assert r.pending['left'] is p and r.stats['commits']==0
    assert p.activation_ns==START+r.period_ns
