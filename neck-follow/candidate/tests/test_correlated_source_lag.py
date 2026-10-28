"""Same-clock duration proof, distinct from absolute source-age uncertainty."""
from dataclasses import replace
import json
import pytest
from teleop_v2.domain import CORRELATED_INFLIGHT_POLICY,INFLIGHT_POLICY,MS,SourceTime
from test_domain import Rig
from test_inflight_admission import precheck

def prepared(delta,*,rate=100,original=True):
    r=Rig(candidate_admission_policy=CORRELATED_INFLIGHT_POLICY,source_clock_rate_bound_ppm=rate)
    r.acquire();base=2**60+12345
    source=SourceTime('xr',r.now-100*MS,r.now-60*MS,r.now+1000*MS,base if original else None)
    old=r.intent(source=source);assert r.s.submit_intent(old,r.now)
    candidate=replace(r.candidate(),planning_deadline_ns=r.now+80*MS)
    token=r.s.register_submitted_candidate('left:1',old,1,r.now+60*MS,candidate.planning_deadline_ns,
        r.s.coupled_revision,'context:1',r.now)
    new=r.intent(sequence=old.sequence+1,source=SourceTime('xr',source.earliest_ns+delta,
        source.latest_ns+delta,source.proof_expires_ns,base+delta if original else None))
    assert r.s.submit_intent(new,r.now)
    return r,old,new,candidate,token

@pytest.mark.parametrize('delta,accepted',[(20*MS,True),(33_333_334,True),(39_996_000,True),(39_996_001,False),(40*MS,False),(50*MS,False)])
def test_integer_relative_bound_preserves40ms_physical_limit_despite_shared40ms_offset_uncertainty(delta,accepted):
    r,old,new,candidate,token=prepared(delta)
    assert new.source.latest_ns-old.source.earliest_ns>40*MS
    expected=(delta*1_000_000+999900-1)//999900
    assert r.s._submitted_source_lag_ns(new.source,old.source)==expected
    assert precheck(r,candidate,token)==accepted
    assert r.s.commit(candidate,r.now,measured_acceleration=(0.,0.),path_and_brake_validated=True,submitted=token)==accepted
    assert candidate.source_deadline_ns==old.source.earliest_ns+200*MS
    if accepted:
        event=r.s.events[-1];assert event.source_original_ns==old.source.original==2**60+12345

def test_missing_originals_retain_conservative_independent_interval_bound():
    r,old,new,candidate,token=prepared(20*MS,original=False)
    assert r.s._submitted_source_lag_ns(new.source,old.source)==60*MS
    assert not precheck(r,candidate,token)

@pytest.mark.parametrize('fence',['stop','release','tracking','focus','health','clock','disconnect','config','scene','calibration','token','state_drift','numerical','source_expiry'])
def test_correlation_cannot_relax_any_other_authority_or_numerical_fence(fence):
    r,old,new,candidate,token=prepared(20*MS);assert precheck(r,candidate,token)
    if fence=='stop':r.s.stop('stop','operator',r.s.session_epoch,r.now)
    elif fence=='release':r.s.grip('left',False,'operator',r.s.session_epoch,r.now)
    elif fence=='tracking':r.s.set_tracking('left',False,r.now)
    elif fence in ('focus','health','clock'):
        r.s.set_health(r.now,**{dict(focus='focused',health='healthy',clock='clock_valid')[fence]:False})
    elif fence=='disconnect':r.s.disconnect(r.s.session_epoch,r.now)
    elif fence=='config':r.s.revise(r.now,config_hash='new')
    elif fence=='scene':r.s.revise(r.now,scene_revision=r.s.scene_revision+1)
    elif fence=='calibration':r.s.calibration_revision+=1
    elif fence=='token':token=None
    elif fence=='state_drift':candidate=replace(candidate,origin_position=(2.,2.))
    elif fence=='source_expiry':r.refresh(r.now+101*MS)
    assert not r.s.commit(candidate,r.now,measured_acceleration=(0.,0.),path_and_brake_validated=fence!='numerical',submitted=token)

@pytest.mark.parametrize('rate',[None,True,-1,10001,1.5])
def test_correlation_requires_declared_finite_clock_rate_bound(rate):
    with pytest.raises(ValueError):Rig(candidate_admission_policy=CORRELATED_INFLIGHT_POLICY,source_clock_rate_bound_ppm=rate)

def test_old_policy_cannot_silently_enable_new_clock_correlation():
    with pytest.raises(ValueError):Rig(candidate_admission_policy=INFLIGHT_POLICY,source_clock_rate_bound_ppm=100)

@pytest.mark.parametrize('proof_rate,accepted',[(0,True),(100,True),(101,False),(10000,False)])
def test_native_action_cannot_use_a_weaker_clock_proof_than_declared_profile(proof_rate,accepted):
    from teleop_v2.actions import ActionDispatcher,WireAction,encode_action
    from teleop_v2.transport import ClockProof
    r=Rig(candidate_admission_policy=CORRELATED_INFLIGHT_POLICY,source_clock_rate_bound_ppm=100)
    r.s.set_tracking('left',False,r.now)
    dispatcher=ActionDispatcher(r.s,select=lambda *args:None)
    source=r.now-MS
    action=WireAction('tracking','one','sim','operator','left',r.s.stamp('left'),1,source,'xr',
        pressed=True,edge_generation=0,edge_source_ns=source)
    proof=ClockProof('xr',0,0,r.now,r.now+1000*MS,proof_rate)
    ack=dispatcher.dispatch(encode_action(action),r.now,authenticated_participant='operator',proof=proof)
    assert ack.accepted==accepted and r.s.channels['left'].tracked==accepted
    if not accepted:assert ack.reason=='clock_rate_bound'

@pytest.mark.parametrize('missing',['authorization','clock_bound',None])
def test_profile_requires_prospective_policy_and_its_authorization(tmp_path,missing):
    from teleop_v2.model import SimulationProfile
    raw=SimulationProfile.load().raw
    raw.update(executor_period_s=.02,candidate_admission_policy=CORRELATED_INFLIGHT_POLICY,
        source_clock_rate_bound_ppm=100,source_clock_correlation_approval_sha256='60a5eb5deff53f31cd1259ca78bd5d0b53873d4d4c3658fdb726d133609f35ef')
    if missing=='authorization':del raw['source_clock_correlation_approval_sha256']
    if missing=='clock_bound':del raw['source_clock_rate_bound_ppm']
    path=tmp_path/'profile.json';path.write_text(json.dumps(raw))
    if missing is not None:
        with pytest.raises(ValueError):SimulationProfile.load(path)
    else:assert SimulationProfile.load(path).raw['max_pursuit_s']==.2
