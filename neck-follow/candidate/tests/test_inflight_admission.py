"""Approved original-intent exception; no numerical/physical acceptance claim."""
from dataclasses import replace
import pytest
from teleop_v2.domain import INFLIGHT_POLICY, INPUT_LIFETIME_NS, MS, SourceTime
from teleop_v2.mapping import Pose
from test_domain import Rig, POSE


def prepared(*, source_proof_ms=1000, frame_proof_ms=1000):
    r = Rig(candidate_admission_policy=INFLIGHT_POLICY)
    r.acquire()
    original = r.intent(source=r.time(epoch='xr', proof=r.now+source_proof_ms*MS),
                        frame=replace(r.frame,valid_until_ns=r.now+frame_proof_ms*MS))
    assert r.s.submit_intent(original,r.now)
    candidate = replace(r.candidate(), planning_deadline_ns=r.now+80*MS)
    token = r.s.register_submitted_candidate('left:1',original,1,r.now+60*MS,
        candidate.planning_deadline_ns,r.s.coupled_revision,'context:1',r.now)
    return r, original, candidate, token


def newer(r, original, lag_ns, *, now_ns=None, earliest_ns=None, goal=POSE):
    at = original.source.latest_ns+lag_ns
    now = at if now_ns is None else now_ns
    r.refresh(now)
    latest = r.intent(sequence=original.sequence+1,source=SourceTime('xr',
        at if earliest_ns is None else earliest_ns,at,now+1000*MS,at),goal=goal)
    assert r.s.submit_intent(latest,now)
    return latest


def precheck(r,candidate,token):
    c=candidate
    return r.s.precheck_candidate(c.channel,c.stamp,c.intent_sequence,c.source_deadline_ns,
        c.planning_deadline_ns,c.coupled_revision,r.now,submitted=token)


@pytest.mark.parametrize('lag,accepted',[(40*MS-1,True),(40*MS,True),(40*MS+1,False)])
def test_source_lag_boundary_keeps_original_deadline_and_logs_actual_input(lag,accepted):
    r,original,candidate,token=prepared()
    latest=newer(r,original,lag)
    assert precheck(r,candidate,token)==accepted
    assert r.s.commit(candidate,r.now,measured_acceleration=(0.,0.),path_and_brake_validated=True,submitted=token)==accepted
    assert r.s.channels['left'].latest is latest
    assert candidate.source_deadline_ns==original.source.earliest_ns+INPUT_LIFETIME_NS
    assert r.s._submitted_candidate is None
    if accepted:
        event=r.s.events[-1]
        assert event.kind=='commit' and event.sequence==original.sequence
        assert event.source_original_ns==original.source.original
    else:
        assert any(event.reason=='candidate_source_lag' for event in r.s.events)


def test_lag_includes_mapped_clock_uncertainty():
    r,original,candidate,token=prepared()
    # The latest source's earliest bound suggests only39ms; its latest bound
    # proves that the source-to-source lag can exceed40ms.
    newer(r,original,40*MS+1,earliest_ns=original.source.earliest_ns+39*MS)
    assert not precheck(r,candidate,token)
    assert r.s.events[-1].reason=='candidate_source_lag'


def test_no_new_input_does_not_refresh_original_expiry_or_proof():
    r,original,_,token=prepared()
    r.s.retire_submitted_candidate(token)
    candidate=replace(r.candidate(),planning_deadline_ns=r.now+INPUT_LIFETIME_NS)
    token=r.s.register_submitted_candidate('left:2',original,1,r.now+180*MS,
        candidate.planning_deadline_ns,r.s.coupled_revision,'context:2',r.now)
    r.refresh(r.now+INPUT_LIFETIME_NS)
    assert not precheck(r,candidate,token)
    assert r.s.events[-1].reason=='source_expired'


@pytest.mark.parametrize('proof',['source','frame'])
def test_new_input_cannot_launder_expired_original_proof_or_presentation(proof):
    r,original,candidate,token=prepared(**{proof+'_proof_ms':10})
    newer(r,original,20*MS)
    assert r.s._intent_reason(r.s.channels['left'].latest,r.now) is None
    assert not precheck(r,candidate,token)
    assert r.s._submitted_candidate is None


def test_precheck_does_not_reserve_permission_through_later_original_proof_expiry():
    r,original,candidate,token=prepared(source_proof_ms=25)
    newer(r,original,20*MS)
    assert precheck(r,candidate,token)
    r.refresh(r.now+6*MS)
    assert not r.s.commit(candidate,r.now,measured_acceleration=(0.,0.),path_and_brake_validated=True,submitted=token)
    assert r.s.events[-1].reason=='source_clock'


@pytest.mark.parametrize('fence',['stop','release','tracking','focus','health','clock','disconnect','config','scene','calibration'])
def test_prechecked_candidate_cannot_survive_authority_fence(fence):
    r,original,candidate,token=prepared();newer(r,original,20*MS)
    assert precheck(r,candidate,token)
    if fence=='stop':r.s.stop('stop','operator',r.s.session_epoch,r.now)
    elif fence=='release':r.s.grip('left',False,'operator',r.s.session_epoch,r.now)
    elif fence=='tracking':r.s.set_tracking('left',False,r.now)
    elif fence in ('focus','health','clock'):
        r.s.set_health(r.now,**{dict(focus='focused',health='healthy',clock='clock_valid')[fence]:False})
    elif fence=='disconnect':r.s.disconnect(r.s.session_epoch,r.now)
    elif fence=='config':r.s.revise(r.now,config_hash='new-config')
    elif fence=='scene':r.s.revise(r.now,scene_revision=r.s.scene_revision+1)
    else:r.s.calibration_revision+=1
    assert not r.s.commit(candidate,r.now,measured_acceleration=(0.,0.),path_and_brake_validated=True,submitted=token)
    assert r.s._submitted_candidate is None


def test_one_use_token_cannot_be_forged_or_replay_same_committed_sequence():
    r,original,candidate,token=prepared()
    assert not precheck(r,candidate,replace(token))
    assert r.s._submitted_candidate is token
    assert r.s.commit(candidate,r.now,measured_acceleration=(0.,0.),path_and_brake_validated=True,submitted=token)
    assert not precheck(r,candidate,token)
    with pytest.raises(ValueError,match='replay'):
        r.s.register_submitted_candidate('left:2',original,1,r.now+60*MS,r.now+80*MS,
            r.s.coupled_revision,'context:2',r.now)


def test_newest_goal_remains_sole_replanning_target_even_for_reversal():
    r,original,candidate,token=prepared()
    reverse=Pose(tuple(-x for x in POSE.position),POSE.orientation)
    latest=newer(r,original,20*MS,goal=reverse)
    assert r.s.commit(candidate,r.now,measured_acceleration=(0.,0.),path_and_brake_validated=True,submitted=token)
    assert r.s.channels['left'].latest is latest and latest.goal==reverse
    assert r.s.events[-1].sequence==original.sequence
    new_token=r.s.register_submitted_candidate('left:2',latest,2,r.now+20*MS,r.now+40*MS,
        r.s.coupled_revision,'context:2',r.now)
    assert new_token.intent is latest
    with pytest.raises(ValueError):
        r.s.register_submitted_candidate('right:3',latest,2,r.now+20*MS,r.now+40*MS,
            r.s.coupled_revision,'context:3',r.now)


@pytest.mark.parametrize('failure',['no_token','deadline','coupled','numerical_proof','measured_drift'])
def test_exception_does_not_relax_remaining_acceptance_fences(failure):
    r,original,candidate,token=prepared();newer(r,original,20*MS)
    if failure=='no_token':token=None
    elif failure=='deadline':candidate=replace(candidate,source_deadline_ns=candidate.source_deadline_ns+1)
    elif failure=='coupled':r.s.coupled_revision+=1
    elif failure=='measured_drift':candidate=replace(candidate,origin_position=(2.,2.))
    assert not r.s.commit(candidate,r.now,measured_acceleration=(0.,0.),
        path_and_brake_validated=failure!='numerical_proof',submitted=token)


def test_strict_default_still_refuses_superseded_candidate():
    r=Rig();r.acquire();original=r.intent();assert r.s.submit_intent(original,r.now)
    candidate=r.candidate();newer(r,original,MS)
    assert not r.s.commit(candidate,r.now,measured_acceleration=(0.,0.),path_and_brake_validated=True)
    assert r.s.events[-1].reason=='candidate_generation'


@pytest.mark.parametrize('policy,period,valid',[(INFLIGHT_POLICY,.02,True),
    (INFLIGHT_POLICY,.01,False),('unapproved_80ms',.02,False),('strict_latest',.01,True)])
def test_profile_explicitly_selects_only_approved_50hz_exception(tmp_path,policy,period,valid):
    import json
    from teleop_v2.model import SimulationProfile
    raw=SimulationProfile.load().raw
    raw['candidate_admission_policy']=policy;raw['executor_period_s']=period
    path=tmp_path/'profile.json';path.write_text(json.dumps(raw))
    if valid:assert SimulationProfile.load(path).raw['candidate_admission_policy']==policy
    else:
        with pytest.raises(ValueError):SimulationProfile.load(path)


@pytest.mark.parametrize('policy',[INFLIGHT_POLICY,'strict_latest'])
@pytest.mark.parametrize('approval,valid',[
    ('3638389e39567a41ab8845adcef13e5ee505025e6a20942326458f22e08449c6',True),
    (None,False),('0'*64,False)])
def test_separate_30ms_profile_requires_its_exact_approval(tmp_path,policy,approval,valid):
    import json
    from teleop_v2.model import SimulationProfile
    raw=SimulationProfile.load().raw
    raw.update(executor_period_s=.03,candidate_admission_policy=policy,owner_period_approval_sha256=approval)
    path=tmp_path/'profile.json';path.write_text(json.dumps(raw))
    if valid:
        actual=SimulationProfile.load(path)
        assert actual.raw['max_pursuit_s']==.2 and actual.raw['physics_period_s']==.002
    else:
        with pytest.raises(ValueError,match='explicit approval'):SimulationProfile.load(path)
