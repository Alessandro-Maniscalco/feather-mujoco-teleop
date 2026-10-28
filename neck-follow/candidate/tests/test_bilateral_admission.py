"""One complete two-arm job: original members, atomic rejection and no replay."""
from dataclasses import replace
import pytest
from teleop_v2.domain import INFLIGHT_POLICY,MS,MotionMode
from test_domain import Rig

def prepared():
    r=Rig(candidate_admission_policy=INFLIGHT_POLICY,submission_policy='complete_bilateral_v1')
    for side in ('left','right'):
        r.acquire(side);assert r.s.submit_intent(r.intent(side),r.now)
    intents=tuple(r.s.channels[s].latest for s in ('left','right'))
    candidates=tuple(r.candidate(s)for s in ('left','right'))
    token=r.s.register_submitted_batch('bilateral:1',intents,1,r.now+30*MS,
        candidates[0].planning_deadline_ns,r.s.coupled_revision,'same-complete-path',r.now)
    return r,candidates,token

def commit(r,candidates,token,accelerations=((0.,0.),(0.,0.)),proof=True):
    return r.s.commit_batch(candidates,r.now,measured_accelerations=accelerations,
        path_and_brake_validated=proof,submitted=token)

def test_exact_two_original_members_commit_once_with_one_coupled_revision():
    r,c,t=prepared();revision=r.s.coupled_revision
    assert commit(r,c,t)
    assert r.s.coupled_revision==revision+1 and r.s._submitted_candidate is None
    assert all(x.mode==MotionMode.ACTIVE and x.last_committed_sequence==0 for x in r.s.channels.values())
    assert [e.channel for e in r.s.events if e.kind=='commit']==['left','right']
    assert not commit(r,c,t)

@pytest.mark.parametrize('fault',['left_release','right_release','tracking','focus','stop','source_expiry',
    'frame_expiry','feedback_expiry','right_drift','left_drift','proof','generation','late','source_lag'])
def test_one_invalid_member_never_partially_commits(fault):
    r,c,t=prepared();before=[(x.last_committed_sequence,x.last_committed_source_ns)for x in r.s.channels.values()]
    acceleration=((0.,0.),(0.,0.));proof=True
    if fault.endswith('_release'):r.s.grip(fault.split('_')[0],False,'operator',r.s.session_epoch,r.now)
    elif fault=='tracking':r.s.set_tracking('right',False,r.now)
    elif fault=='focus':r.s.set_health(r.now,focused=False)
    elif fault=='stop':r.s.stop('B','operator',r.s.session_epoch,r.now)
    elif fault=='source_expiry':r.refresh(r.now+200*MS)
    elif fault=='frame_expiry':r.records[t.members[1].intent.presented_frame.reference]=r.time(r.now-501*MS)
    elif fault=='feedback_expiry':r.now+=251*MS
    elif fault=='right_drift':acceleration=((0.,0.),(1.,0.))
    elif fault=='left_drift':acceleration=((1.,0.),(0.,0.))
    elif fault=='proof':proof=False
    elif fault=='generation':c=(c[0],replace(c[1],stamp=replace(c[1].stamp,grab_generation=c[1].stamp.grab_generation+1)))
    elif fault=='late':r.refresh(r.now+100*MS)
    elif fault=='source_lag':
        r.refresh(r.now+41*MS);assert r.s.submit_intent(r.intent('right',sequence=1),r.now)
    assert not commit(r,c,t,acceleration,proof)
    assert [(x.last_committed_sequence,x.last_committed_source_ns)for x in r.s.channels.values()]==before
    assert not any(e.kind=='commit'for e in r.s.events)
    assert r.s._submitted_candidate is None

def test_single_commit_cannot_consume_one_member_and_copied_batch_has_no_authority():
    r,c,t=prepared()
    assert not r.s.commit(c[0],r.now,measured_acceleration=(0.,0.),path_and_brake_validated=True,submitted=t.members[0])
    assert not commit(r,c,replace(t))
    assert r.s._submitted_candidate is t and commit(r,c,t)

def test_registration_is_one_record_and_failed_second_member_leaves_no_record():
    r,c,t=prepared()
    with pytest.raises(ValueError):r.s.register_submitted_batch('other',tuple(x.intent for x in t.members),1,r.now+30*MS,
        r.now+100*MS,r.s.coupled_revision,'context',r.now)
    r.s.retire_submitted_candidate(t)
    bad=replace(t.members[1].intent,stamp=replace(t.members[1].intent.stamp,grab_generation=999))
    with pytest.raises(ValueError):r.s.register_submitted_batch('other',(t.members[0].intent,bad),1,r.now+30*MS,
        r.now+100*MS,r.s.coupled_revision,'context',r.now)
    assert r.s._submitted_candidate is None

def test_both_originals_can_be_superseded_within_40ms_without_renewing_their_deadlines():
    r,c,t=prepared();r.refresh(r.now+39*MS)
    for side in ('left','right'):assert r.s.submit_intent(r.intent(side,sequence=1),r.now)
    assert commit(r,c,t)
    assert all(x.last_committed_sequence==0 and x.latest.sequence==1 for x in r.s.channels.values())
