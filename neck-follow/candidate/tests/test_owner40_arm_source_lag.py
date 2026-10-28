"""Bounded submitted-arm policy for40ms owner/60Hz source, with old fences."""
from dataclasses import replace
import pytest
from teleop_v2.domain import SourceTime,MS,CORRELATED_INFLIGHT_POLICY
from test_domain import Rig
from test_inflight_admission import precheck

POLICY80='submitted_source_rate_correlated_80ms_v3'

def prepared(delta,policy=POLICY80):
    r=Rig(candidate_admission_policy=policy,source_clock_rate_bound_ppm=100);r.acquire()
    source=SourceTime('xr',r.now-120*MS,r.now-90*MS,r.now+1000*MS,2**60+12345)
    old=r.intent(source=source);assert r.s.submit_intent(old,r.now)
    candidate=replace(r.candidate(),planning_deadline_ns=r.now+70*MS)
    token=r.s.register_submitted_candidate('left:original',old,1,r.now+40*MS,candidate.planning_deadline_ns,
        r.s.coupled_revision,'context:original',r.now)
    new=r.intent(sequence=old.sequence+1,source=SourceTime('xr',source.earliest_ns+delta,source.latest_ns+delta,
        source.proof_expires_ns,source.original+delta))
    assert r.s.submit_intent(new,r.now)
    return r,old,candidate,token

@pytest.mark.parametrize('delta',[42_700_000,61_399_999])
def test_original_252_supersession_deltas_reproduce_legacy_rejection(delta):
    r,old,c,token=prepared(delta,CORRELATED_INFLIGHT_POLICY)
    assert not precheck(r,c,token)
    assert r.s.events[-1].reason=='candidate_source_lag'

@pytest.mark.parametrize('delta,accepted',[(42_700_000,True),(61_399_999,True),(79_992_000,True),(79_992_001,False),(80*MS,False)])
def test_explicit80ms_policy_uses_original_integer_clock_bound(delta,accepted):
    r,old,c,token=prepared(delta)
    assert precheck(r,c,token)==accepted
    assert r.s.commit(c,r.now,measured_acceleration=(0.,0.),path_and_brake_validated=True,submitted=token)==accepted
    assert c.source_deadline_ns==old.source.earliest_ns+200*MS
    if accepted:assert r.s.events[-1].source_original_ns==old.source.original

@pytest.mark.parametrize('fence',['stop','release','tracking','focus','health','clock','disconnect','config','scene','calibration','token','state_drift','numerical','source_expiry'])
def test80ms_cannot_relax_any_other_fence(fence):
    r,old,c,token=prepared(61_399_999);assert precheck(r,c,token)
    if fence=='stop':r.s.stop('stop','operator',r.s.session_epoch,r.now)
    elif fence=='release':r.s.grip('left',False,'operator',r.s.session_epoch,r.now)
    elif fence=='tracking':r.s.set_tracking('left',False,r.now)
    elif fence in('focus','health','clock'):r.s.set_health(r.now,**{dict(focus='focused',health='healthy',clock='clock_valid')[fence]:False})
    elif fence=='disconnect':r.s.disconnect(r.s.session_epoch,r.now)
    elif fence=='config':r.s.revise(r.now,config_hash='new')
    elif fence=='scene':r.s.revise(r.now,scene_revision=r.s.scene_revision+1)
    elif fence=='calibration':r.s.calibration_revision+=1
    elif fence=='token':token=None
    elif fence=='state_drift':c=replace(c,origin_position=(2.,2.))
    elif fence=='source_expiry':r.refresh(r.now+81*MS)
    assert not r.s.commit(c,r.now,measured_acceleration=(0.,0.),path_and_brake_validated=fence!='numerical',submitted=token)

def test80ms_retains_original_release_and_single_submission_order():
    r,old,c,token=prepared(61_399_999)
    assert r.s.commit(c,r.now,measured_acceleration=(0.,0.),path_and_brake_validated=True,submitted=token)
    assert not r.s.commit(c,r.now,measured_acceleration=(0.,0.),path_and_brake_validated=True,submitted=token)

@pytest.mark.parametrize('mutation',[None,'period20','period30','missing_revision','wrong_revision','clock_bound'])
def test_profile80_is_explicit_and_scoped_to40ms_owner(tmp_path,mutation):
    import json
    from teleop_v2.model import PROJECT,SimulationProfile
    path=PROJECT/'profiles/normal-teleop-zed-rgb640-avc-owner40-group1-statev2-roll-v070-head60-arm80-prospective.json'
    raw=json.loads(path.read_text())
    if mutation=='period20':raw['executor_period_s']=.02
    elif mutation=='period30':raw['executor_period_s']=.03
    elif mutation=='missing_revision':del raw['candidate_admission_approval_sha256']
    elif mutation=='wrong_revision':raw['candidate_admission_approval_sha256']='0'*64
    elif mutation=='clock_bound':del raw['source_clock_rate_bound_ppm']
    p=tmp_path/'profile.json';p.write_text(json.dumps(raw))
    if mutation is None:assert SimulationProfile.load(p).raw['max_pursuit_s']==.2
    else:
        with pytest.raises(ValueError):SimulationProfile.load(p)
