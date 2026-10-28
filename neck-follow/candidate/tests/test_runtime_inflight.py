"""Owner-issued submission binding and final fences with deterministic plant."""
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest
from teleop_v2.domain import INFLIGHT_POLICY, MS, SourceTime
from teleop_v2.motion import JointState
from teleop_v2.runtime import SimulationRuntime
from test_candidate_runtime import rig, due, START


def ready():
    r,intent=rig(candidate_admission_policy=INFLIGHT_POLICY)
    r.period_ns=20*MS;r.physics_steps=10;r.planning_policy='serialized_fair_v1'
    due(r,intent,.15)
    p=r.pending['left'];p.activation_ns=START+20*MS;p.activation_tick=1;r.tick_index=1
    p.admission_token=r.supervisor.register_submitted_candidate(p.identity,intent,p.activation_tick,
        p.activation_ns,p.activation_ns+r.period_ns,p.coupled_revision,'context',START)
    p.context_token='context'
    p.result.payload.update(context_token='context',origin=p.origin,other_origin=p.other_origin)
    latest=replace(intent,sequence=1,source=SourceTime('local-monotonic',START+15*MS,START+15*MS,START+1000*MS))
    r._observe(START+20*MS)
    assert r.supervisor.submit_intent(latest,START+20*MS)
    return r,intent,p,latest


def test_original_plan_commits_with_fresh_latest_without_deadline_extension():
    r,original,p,latest=ready();r._commit_due(START+20*MS)
    assert r.stats['commits']==1 and r.supervisor._submitted_candidate is None
    assert not r.pending and r.committed_sources['left'] is original.source
    assert r.supervisor.channels['left'].latest is latest
    assert r.references['left'].deadline_ns<=original.source.earliest_ns+200*MS
    event=next(e for e in r.trace.events if e.get('kind')=='commit')
    assert event['sequence']==0 and event['latest_sequence']==1
    assert event['source_lag_upper_ns']==15*MS and event['admission_policy']==INFLIGHT_POLICY


@pytest.mark.parametrize('change',['identity','activation_ns','activation_tick','intent','context_token'])
def test_mutated_owner_pending_context_cannot_reuse_submission_authority(change):
    r,original,p,latest=ready()
    if change=='identity':p.identity='forged'
    elif change=='activation_ns':p.activation_ns+=1
    elif change=='activation_tick':p.activation_tick=0
    elif change=='intent':p.intent=latest
    else:p.context_token='forged-context'
    r._commit_due(START+20*MS)
    assert not r.stats['commits'] and not r.pending
    assert r.supervisor._submitted_candidate is None
    assert r.trace.events[-1]['reason']=='submitted_context_mismatch'


@pytest.mark.parametrize('failure',['missing','late','numerical','other_origin','scene','exception'])
def test_every_terminal_path_retires_token(failure):
    r,_,p,_=ready()
    if failure=='missing':p.result=None
    elif failure=='late':p.result.finished_ns=p.activation_ns
    elif failure=='numerical':p.result.payload={'accepted':False,'reason':'collision'}
    elif failure=='other_origin':r.references['right'].state=JointState(np.ones(7),np.zeros(7),np.zeros(7))
    elif failure=='scene':r.validator.drift_valid=lambda *_:False
    else:p.result.payload={}
    if failure=='exception':
        with pytest.raises(KeyError):r._commit_due(START+20*MS)
    else:r._commit_due(START+20*MS)
    assert not r.stats['commits'] and not r.pending
    assert r.supervisor._submitted_candidate is None


def test_clock_is_rechecked_after_decode_before_admission():
    r,_,p,_=ready()
    # A delayed decode is not allowed to turn its old tick-start time into
    # a valid final planning deadline. No physics is required for this fence.
    values=iter([START+20*MS,START+40*MS,START+40*MS])
    r._commit_due(START+20*MS,clock=lambda:next(values))
    assert not r.stats['commits']
    assert r.supervisor.events[-1].reason=='candidate_deadline'
    assert r.supervisor._submitted_candidate is None


@pytest.mark.parametrize('motion_policy',['position_target','resolved_rate_regression_v1'])
def test_worker_submit_refusal_does_not_mint_token_and_success_does(motion_policy):
    r,original=rig(candidate_admission_policy=INFLIGHT_POLICY)
    r.period_ns=20*MS;r.physics_steps=10;r.planning_policy='serialized_fair_v1'
    r.motion_policy=motion_policy
    from teleop_v2.source_history import SourceHistory
    r._source_histories={side:SourceHistory() for side in ('left','right')}
    r._planning_preferred='left';r._planning_preference_until_ns=0
    class Worker:
        accept=False
        def submit(self,job):self.job=job;return self.accept
    worker=Worker();r.workers={'left':worker}
    r._schedule(START)
    assert not r.pending and r.supervisor._submitted_candidate is None
    worker.accept=True;r._schedule(START)
    pending=r.pending['left'];token=pending.admission_token
    assert token is r.supervisor._submitted_candidate and token.intent is original
    assert token.identity==worker.job.identity and token.context_token==worker.job.payload['context_token']
    assert token.activation_ns==START+20*MS and token.planning_deadline_ns==START+40*MS
    assert 'admission_token' not in worker.job.payload
    if motion_policy=='resolved_rate_regression_v1':
        assert worker.job.payload['intent'] is original
        assert worker.job.payload['horizon_s']==.18


def test_pending_token_retires_on_close():
    r,_,_,_=ready();r.workers={}
    r.close();assert r.supervisor._submitted_candidate is None


@pytest.mark.parametrize('motion_policy',['position_target','resolved_rate_regression_v1'])
@pytest.mark.parametrize('planning_policy',['independent_latest','serialized_fair_v1'])
def test_actual_profile_gate_requires_one_global_submission_before_model_creation(tmp_path,monkeypatch,motion_policy,planning_policy):
    import json
    import teleop_v2.runtime as module
    from teleop_v2.model import SimulationProfile
    raw=SimulationProfile.load().raw
    raw.update(executor_period_s=.02,candidate_admission_policy=INFLIGHT_POLICY)
    profile=tmp_path/'profile.json';profile.write_text(json.dumps(raw))
    class ReachedModel(Exception):pass
    def model(**kwargs):raise ReachedModel()
    monkeypatch.setattr(module,'RobotModel',model)
    expected=ReachedModel if planning_policy=='serialized_fair_v1' else ValueError
    with pytest.raises(expected):
        SimulationRuntime(profile_path=profile,motion_policy=motion_policy,planning_policy=planning_policy)
