"""A descriptor already predicts its finite-progress brake before activation."""
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest
from teleop_v2.domain import INFLIGHT_POLICY,MotionMode
from teleop_v2.model import SimulationProfile
from teleop_v2.motion import PolynomialPhase,PolynomialTrajectory
from teleop_v2.planner import PathCertificate
from teleop_v2.polynomial_codec import encode_polynomial
from teleop_v2.runtime import context_state
from test_candidate_runtime import START,rig,add_right_intent
from test_runtime_rate_policy import Worker

POLICY='forecast_source_progress_brake_v2'

def predicted_brake_runtime(*,velocity=0.,both=False,wall_remaining_ns=None):
    r,intent=rig(candidate_admission_policy=INFLIGHT_POLICY);add_right_intent(r)
    r.reference_horizon_policy='source_and_simulation_budget_v2'
    r.reference_transition_policy=POLICY
    r.supervisor.reference_transition_policy=POLICY
    r.profile=SimulationProfile(dict(r.profile.raw,reference_horizon_policy=r.reference_horizon_policy,
        reference_transition_policy=POLICY))
    for side in ('left','right'):r.references[side].profile=r.profile.for_side(side)
    r.period_ns=30_000_000;r.physics_steps=15;r.candidate_commit_phase='end_of_submission_cycle_v1'
    r.planning_policy='serialized_fair_v1';r._planning_preferred='left';r._planning_preference_until_ns=0
    right=r.references['right'];r.supervisor.channels['right'].mode=MotionMode.ACTIVE
    path=PolynomialTrajectory(.2,tuple((PolynomialPhase(.2,0.,velocity,0.,0.),) for _ in range(7)))
    right.state=path.sample(0.)
    right.commit(path,START+180_000_000,pursuit_budget_ns=4_000_000)
    r._reference_paths['right']=(path,encode_polynomial(path))
    if wall_remaining_ns is not None:
        right.deadline_ns=START+wall_remaining_ns
        right.pursuit_budget_ns=100_000_000
    if both:
        old=PolynomialTrajectory(.2,tuple((PolynomialPhase(.2,0.,0.,0.,0.),) for _ in range(7)))
        r.references['left'].commit(old,START+180_000_000,pursuit_budget_ns=4_000_000)
        r._reference_paths['left']=(old,encode_polynomial(old));r.supervisor.channels['left'].mode=MotionMode.ACTIVE
    r.workers={'left':Worker()};r._poll=lambda:None
    r._schedule(START)
    pending=r.pending['left']
    own=PolynomialTrajectory(.15,tuple((PolynomialPhase(.15,0.,0.,0.,0.),) for _ in range(7)))
    cert=PathCertificate(True,'validated',1,1,.1,.3,'model',np.zeros(14),123,proof_kind='scheduled')
    pending.result=SimpleNamespace(error=None,started_ns=START+1,finished_ns=START+2,payload={
        'accepted':True,'path':own,'certificate':cert,'origin':r.references['left'].state,
        'other_origin':context_state(r.workers['left'].jobs[0].payload['references']['right'],.03,START,right.profile),
        'context_token':pending.context_token})
    return r,intent,pending

def test_scheduled_descriptor_brake_does_not_cancel_its_own_exact_future_context():
    r,intent,p=predicted_brake_runtime()
    r.step(START)
    assert r.stats['commits']==1
    assert r.committed_sources['left'] is intent.source
    assert not r.pending

@pytest.mark.parametrize('remaining',(1,1_999_999,2_000_000,2_000_001,4_000_000,21_070_272,24_999_999,25_000_000))
def test_original_wall_cutoff_is_quantized_like_actual_owner_and_does_not_cancel_predicted_context(remaining):
    r,_,p=predicted_brake_runtime(velocity=.01,wall_remaining_ns=remaining)
    expected=p.result.payload['other_origin']
    r.step(START)
    for field in ('position','velocity','acceleration'):
        np.testing.assert_allclose(getattr(r.references['right'].state,field),getattr(expected,field),atol=1e-12,rtol=0)
    assert r.stats['commits']==1

@pytest.mark.parametrize('velocity',(0.,.01,-.01))
@pytest.mark.parametrize('both',(False,True))
def test_predicted_complete_brake_matches_actual_nonzero_pva_and_both_reference_transitions(velocity,both):
    r,intent,p=predicted_brake_runtime(velocity=velocity,both=both)
    expected=p.result.payload['other_origin'];revision=r.supervisor.coupled_revision
    r.step(START)
    assert r.stats['commits']==1 and r.supervisor.coupled_revision==revision+1
    for field in ('position','velocity','acceleration'):
        np.testing.assert_allclose(getattr(r.references['right'].state,field),getattr(expected,field),atol=1e-12,rtol=0)
    events=[e for e in r.trace.events if e.get('kind')=='forecast_reference_brake']
    assert len(events)==1+int(both) and all(e['identity']==p.identity for e in events)

@pytest.mark.parametrize('mutation',('legacy','path','elapsed','deadline','budget_more','budget_less',
    'stop','release_self','release_peer','tracking','health','coupled','wall_expiry'))
def test_unannounced_or_permission_changing_transition_still_retires_pending(mutation):
    r,_,p=predicted_brake_runtime();ref=r.references['right']
    if mutation=='legacy':r.reference_transition_policy=r.supervisor.reference_transition_policy='invalidate_all_brakes_v1'
    elif mutation=='path':ref.path=PolynomialTrajectory(.2,ref.path.axes)
    elif mutation=='elapsed':ref.elapsed=.001
    elif mutation=='deadline':ref.deadline_ns-=1
    elif mutation=='budget_more':ref.pursuit_budget_ns+=1
    elif mutation=='budget_less':ref.pursuit_budget_ns-=1
    elif mutation=='stop':r.supervisor.stop('s','operator','session',START)
    elif mutation=='release_self':r.supervisor.grip('left',False,'operator','session',START)
    elif mutation=='release_peer':r.supervisor.grip('right',False,'operator','session',START)
    elif mutation=='tracking':r.supervisor.set_tracking('right',False,START)
    elif mutation=='health':r.supervisor.set_health(START,healthy=False)
    elif mutation=='coupled':r.supervisor._brake('right','unexpected',START,invalidate=False)
    else:ref.deadline_ns=START+4_000_000
    r.step(START)
    assert not r.stats['commits'] and not r.pending
    assert not any(e.get('kind')=='forecast_reference_brake' for e in r.trace.events)

def test_forecast_brake_does_not_reset_genuine_still_fresh_pose_history():
    from teleop_v2.source_history import SourceHistory
    r,_,_=predicted_brake_runtime()
    r.motion_policy='resolved_rate_regression_v1';r._history_brake_markers={side:None for side in ('left','right')}
    r._source_histories={side:SourceHistory() for side in ('left','right')}
    for side in ('left','right'):r._source_histories[side].observe(r.supervisor.channels[side].latest,START)
    cutoff=r.supervisor.channels['right'].history_reset_ns
    r.step(START)
    assert r.stats['commits']==1 and len(r._source_histories['right'].snapshot())==1
    assert r.supervisor.channels['right'].history_reset_ns==cutoff
    r.supervisor._brake('right','unannounced',START+31_000_000,invalidate=False)
    assert r.supervisor.channels['right'].history_reset_ns==START+31_000_000

@pytest.mark.parametrize('change',('unknown','missing_window','wrong_window'))
def test_numerical_retention_requires_original_window_profile(tmp_path,change):
    import json
    from teleop_v2.domain import CORRELATED_INFLIGHT_POLICY
    raw=dict(SimulationProfile.load().raw,executor_period_s=.02,
        candidate_admission_policy=CORRELATED_INFLIGHT_POLICY,source_clock_rate_bound_ppm=100,
        source_clock_correlation_approval_sha256='60a5eb5deff53f31cd1259ca78bd5d0b53873d4d4c3658fdb726d133609f35ef',
        source_history_clock_policy='source_original_rate_bounded_v1',
        source_history_clock_approval_sha256='60a5eb5deff53f31cd1259ca78bd5d0b53873d4d4c3658fdb726d133609f35ef',
        operator_pose_history_policy='original_browser_intent_window_v1',
        operator_numerical_history_policy='acquired_grab_pose_samples_v2')
    path=tmp_path/'profile.json';path.write_text(json.dumps(raw));SimulationProfile.load(path)
    if change=='unknown':raw['operator_numerical_history_policy']='typo'
    elif change=='missing_window':raw.pop('operator_pose_history_policy')
    else:raw['operator_pose_history_policy']='typo'
    path.write_text(json.dumps(raw))
    with pytest.raises(ValueError):SimulationProfile.load(path)

def test_domain_cannot_preserve_a_forged_or_retired_submission():
    r,_,p=predicted_brake_runtime();s=r.supervisor;before=s.coupled_revision
    assert not s.forecast_progress_brake('right',START,submitted=replace(p.admission_token))
    assert not s.forecast_progress_brake('missing',START,submitted=p.admission_token)
    s.retire_submitted_candidate(p.admission_token)
    assert not s.forecast_progress_brake('right',START,submitted=p.admission_token)
    assert s.coupled_revision==before and s.channels['right'].mode==MotionMode.ACTIVE

@pytest.mark.parametrize('field',('reference_transition_policy','reference_horizon_policy','candidate_commit_phase'))
def test_selected_transition_profile_rejects_incompatible_configuration(tmp_path,field):
    import json
    raw=dict(SimulationProfile.load().raw,reference_transition_policy=POLICY,
        executor_period_s=.02,candidate_admission_policy=INFLIGHT_POLICY,
        reference_horizon_policy='source_and_simulation_budget_v2',candidate_commit_phase='end_of_submission_cycle_v1')
    path=tmp_path/'profile.json';path.write_text(json.dumps(raw));SimulationProfile.load(path)
    if field=='reference_transition_policy':raw[field]='typo'
    elif field=='reference_horizon_policy':raw[field]='commit_wall_deadline_v1'
    else:raw[field]='next_cycle_v1'
    path.write_text(json.dumps(raw))
    with pytest.raises(ValueError):SimulationProfile.load(path)
