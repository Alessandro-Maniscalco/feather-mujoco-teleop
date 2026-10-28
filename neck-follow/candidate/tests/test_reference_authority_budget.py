"""Original source expiry and proved simulation progress are independent."""
from dataclasses import replace
import numpy as np
import pytest
from teleop_v2.motion import BrakeTrajectory,JointState,PolynomialPhase,PolynomialTrajectory,ReferenceExecutor
from teleop_v2.model import SimulationProfile
from teleop_v2.runtime import ReferenceContext,context_forecast,context_state,FRESH_RETRY_POLICY
from teleop_v2.domain import SourceTime
from teleop_v2.polynomial_codec import encode_polynomial
from test_end_cycle_admission import candidate
from test_candidate_runtime import START,add_right_intent
from test_runtime_rate_policy import Worker

POLICY='source_and_simulation_budget_v2'

def ready_budget_candidate():
    r,intent,p=candidate()
    r.reference_horizon_policy=POLICY
    p.pursuit_horizons={'left':.1,'right':.15}
    p.result.payload['certificate']=replace(p.result.payload['certificate'],proof_kind='scheduled',horizon_s=.3)
    other=r.references['right']
    other.path=PolynomialTrajectory(.5,tuple((PolynomialPhase(.5,0.,0.,0.,0.),) for _ in range(7)))
    other.mode='pursuit';other.elapsed=0.;other.deadline_ns=START+180_000_000
    other.pursuit_budget_ns=150_000_000
    return r,intent,p

def test_early_commit_does_not_consume_opposite_source_deadline_or_renew_own_source():
    r,intent,p=ready_budget_candidate();other=r.references['right'];original_other=other.deadline_ns
    r._commit_due(START+24_000_000,end_of_cycle=True)
    assert r.stats['commits']==1
    assert other.deadline_ns==original_other
    assert r.references['left'].deadline_ns==intent.source.earliest_ns+200_000_000
    assert r.references['left'].pursuit_budget_ns==100_000_000
    assert other.pursuit_budget_ns==150_000_000


def moving_reference(budget=10_000_000,deadline=START+200_000_000):
    profile=SimulationProfile.load().for_side('left')
    ref=ReferenceExecutor(np.zeros(7),profile)
    # Nonzero jerk makes an unwanted ordinary step distinguishable from brake.
    path=PolynomialTrajectory(.2,tuple((PolynomialPhase(.2,0.,0.,0.,.5),) for _ in range(7)))
    ref.commit(path,deadline,pursuit_budget_ns=budget)
    return ref,path


@pytest.mark.parametrize('budget',(2_000_000,3_999_999,10_000_000,11_000_000,199_999_999))
def test_burst_progress_never_exceeds_its_proved_budget_even_with_no_wall_elapsed(budget):
    ref,path=moving_reference(budget)
    steps=budget//2_000_000
    for step in range(steps):
        assert ref.mode=='pursuit'
        ref.advance(.002,START+1)
        assert ref.pursuit_budget_ns==budget-(step+1)*2_000_000
        np.testing.assert_allclose(ref.state.position,path.sample((step+1)*.002).position,atol=1e-15,rtol=0)
    origin=ref.state
    expected=BrakeTrajectory(origin,ref.profile).sample(.002)
    ref.advance(.002,START+1)
    assert ref.mode in ('braking','hold') and ref.pursuit_budget_ns is None
    for field in ('position','velocity','acceleration'):
        np.testing.assert_allclose(getattr(ref.state,field),getattr(expected,field),atol=1e-15,rtol=0)
    assert ref.deadline_ns==START+200_000_000


def test_original_wall_expiry_dominates_even_with_unconsumed_progress_budget():
    ref,_=moving_reference(150_000_000,START+3_000_000)
    ref.advance(.002,START+3_000_000)
    assert ref.mode in ('braking','hold') and ref.pursuit_budget_ns is None
    assert not np.any(ref.state.velocity)


@pytest.mark.parametrize('dt',(0.,1e-15,.001,.0020000001,.003,float('nan'),float('inf')))
def test_progress_budget_cannot_be_bypassed_by_rounding_subnanosecond_steps(dt):
    ref,_=moving_reference();before=(ref.state,ref.elapsed,ref.pursuit_budget_ns)
    with pytest.raises(ValueError):ref.advance(dt,START+1)
    assert (ref.state,ref.elapsed,ref.pursuit_budget_ns)==before


@pytest.mark.parametrize('field,value',(('left',0),('left',-1),('left',float('nan')),('right',float('inf'))))
def test_invalid_owner_proved_horizons_cannot_mutate_domain_or_reference(field,value):
    r,_,p=ready_budget_candidate();p.pursuit_horizons[field]=value
    before=r.supervisor.coupled_revision
    r._commit_due(START+24_000_000,end_of_cycle=True)
    assert r.supervisor.coupled_revision==before and not r.stats['commits']
    assert r.references['left'].mode=='hold'


@pytest.mark.parametrize('value',(True,False,0,-1,1.5,float('nan'),float('inf'),200_000_001,'100'))
def test_invalid_progress_budget_rejected_before_reference_mutation(value):
    ref,path=moving_reference()
    before=(ref.path,ref.elapsed,ref.state,ref.deadline_ns,ref.pursuit_budget_ns)
    with pytest.raises(ValueError):ref.commit(path,START+999_000_000,pursuit_budget_ns=value)
    assert (ref.path,ref.elapsed,ref.state,ref.deadline_ns,ref.pursuit_budget_ns)==before


@pytest.mark.parametrize('budget',(0,1,2_000_000,3_999_999,10_000_000,11_000_000))
def test_worker_forecast_matches_exact_quantized_owner_progress_and_complete_brake(budget):
    ref,path=moving_reference(max(1,budget));ref.pursuit_budget_ns=budget
    context=ReferenceContext('pursuit',ref.state,0.,ref.deadline_ns,encode_polynomial(path),None,budget)
    for step in range(1,25):
        ref.advance(.002,START+1)
        for fn in (context_state,lambda *args:context_forecast(*args).sample(0.)):
            expected=fn(context,step*.002,START,ref.profile)
            for field in ('position','velocity','acceleration'):
                np.testing.assert_allclose(getattr(ref.state,field),getattr(expected,field),atol=1e-12,rtol=0)


@pytest.mark.parametrize('value',(None,True,-1,1.5,float('nan'),200_000_001))
def test_new_profile_rejects_missing_or_invalid_worker_context_budget(value):
    ref,path=moving_reference()
    profile=SimulationProfile(dict(ref.profile.raw,reference_horizon_policy=POLICY))
    context=ReferenceContext('pursuit',ref.state,0.,ref.deadline_ns,encode_polynomial(path),None,value)
    for fn in (context_state,context_forecast):
        with pytest.raises(ValueError):fn(context,.03,START,profile)


@pytest.mark.parametrize('fence',('stop','release','coupled','stale'))
def test_new_budget_policy_keeps_original_commit_fences(fence):
    r,intent,p=ready_budget_candidate();now=START+24_000_000
    if fence=='stop':r.supervisor.stop('s','operator','session',now)
    elif fence=='release':r.supervisor.grip('left',False,'operator','session',now)
    elif fence=='coupled':r.supervisor._brake('right','test',now,invalidate=False)
    else:
        now=START+50_000_000
        fresh=replace(intent,sequence=3,source=SourceTime('local-monotonic',now,now,START+1_000_000_000))
        assert r.supervisor.submit_intent(fresh,now)
    r._commit_due(now,end_of_cycle=True)
    assert not r.stats['commits'] and not r.pending


@pytest.mark.parametrize('already_retry',(False,True))
def test_only_first_completed_source_lag_rejection_requests_one_fresh_retry(already_retry):
    r,intent,p=ready_budget_candidate();p.fresh_retry=already_retry
    r.source_lag_retry_policy=FRESH_RETRY_POLICY;r._fresh_retry_channel=None
    now=START+50_000_000
    fresh=replace(intent,sequence=3,source=SourceTime('local-monotonic',now,now,START+1_000_000_000))
    assert r.supervisor.submit_intent(fresh,now)
    r._commit_due(now,end_of_cycle=True)
    assert r.supervisor.events[-1].reason=='candidate_source_lag'
    assert not r.stats['commits']
    assert r._fresh_retry_channel==('left' if not already_retry else None)


@pytest.mark.parametrize('coverage',('enough','wall_short','budget_short','hold','released'))
def test_fresh_retry_uses_newest_input_once_only_if_opposite_arm_remains_covered(coverage):
    r,intent,p=ready_budget_candidate();r.pending.clear()
    r.supervisor.retire_submitted_candidate(p.admission_token)
    add_right_intent(r)
    r.planning_policy='serialized_fair_v1';r.motion_policy='position_target'
    r._planning_preferred='right';r._planning_preference_until_ns=0
    r.source_lag_retry_policy=FRESH_RETRY_POLICY;r._fresh_retry_channel='left'
    r.workers={side:Worker() for side in ('left','right')}
    now=START+50_000_000;required=2*r.period_ns+round(r.physics_dt*1e9)
    peer=r.references['right'];peer.deadline_ns=now+required;peer.pursuit_budget_ns=required
    r._reference_paths['right']=(peer.path,encode_polynomial(peer.path))
    if coverage=='wall_short':peer.deadline_ns-=1
    elif coverage=='budget_short':peer.pursuit_budget_ns-=1
    elif coverage=='hold':peer.path=None;peer.mode='hold';peer.pursuit_budget_ns=None
    if coverage=='released':
        assert r.supervisor.grip('left',False,'operator','session',now)
    else:
        newest=replace(intent,sequence=3,source=SourceTime('local-monotonic',now,now,START+1_000_000_000))
        assert r.supervisor.submit_intent(newest,now)
    r._schedule(now)
    selected='left' if coverage=='enough' else 'right'
    assert set(r.pending)=={selected} and r._fresh_retry_channel is None
    submitted=r.pending[selected]
    assert submitted.fresh_retry==(coverage=='enough')
    if coverage=='enough':
        assert submitted.intent is newest and submitted.intent is not intent
        assert submitted.pursuit_budgets_ns['right']==required-r.period_ns
        assert r._planning_preferred=='right'


@pytest.mark.parametrize('field',('reference_horizon_policy','source_lag_retry_policy'))
@pytest.mark.parametrize('value',(None,False,1,'typo',{},[]))
def test_profile_policy_values_are_explicit(tmp_path,field,value):
    import json
    raw=dict(SimulationProfile.load().raw,**{field:value})
    path=tmp_path/'profile.json';path.write_text(json.dumps(raw))
    with pytest.raises(ValueError):SimulationProfile.load(path)
