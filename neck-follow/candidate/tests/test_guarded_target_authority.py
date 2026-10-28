"""Guarded target authority is perarm, original, bounded and independent of proof tokens."""
from dataclasses import replace
import pytest
from test_domain import Rig,MS
from teleop_v2.domain import MotionMode,SourceTime
def ready():
 r=Rig();r.acquire("left");r.acquire("right")
 a=r.intent("left",1);b=r.intent("right",1)
 assert r.s.submit_intent(a,r.now)and r.s.submit_intent(b,r.now)
 return r,a,b
def admit(r,a,**kw):
 args=dict(submitted_ns=r.now,worker_deadline_ns=r.now+40*MS,identity="original-worker-target",region_identity="qualified-region",local_guard_validated=True);args.update(kw)
 return r.s.admit_guarded_target(a,r.now,**args)
def test_independent_original_targets_do_not_share_a_legacy_whole_path_token():
 r,a,b=ready();assert admit(r,a);assert admit(r,b)
 assert all(c.mode==MotionMode.ACTIVE for c in r.s.channels.values())
 assert r.s._submitted_candidate is None
 assert not admit(r,a)
@pytest.mark.parametrize("fault",["region","stop","clock","frame","generation","feedback","source_expired","worker_deadline","future_submission","renewed_worker_deadline","wrong_participant"])
def test_guard_or_original_authority_loss_never_authorizes_target(fault):
 r,a,_=ready();kw={}
 if fault=="region":kw["local_guard_validated"]=False
 elif fault=="stop":r.s.stop("B","operator",r.s.session_epoch,r.now)
 elif fault=="clock":a=replace(a,source=replace(a.source,proof_expires_ns=r.now-1))
 elif fault=="frame":a=replace(a,presented_frame=replace(a.presented_frame,reference=replace(a.presented_frame.reference,frame_id=999)))
 elif fault=="generation":a=replace(a,stamp=replace(a.stamp,grab_generation=a.stamp.grab_generation+1))
 elif fault=="feedback":r.s.channels["left"].observation=replace(r.s.channels["left"].observation,field_times=(r.time(r.now-251*MS),)*3)
 elif fault=="source_expired":r.refresh(r.now+200*MS)
 elif fault=="worker_deadline":kw["worker_deadline_ns"]=r.now
 elif fault=="future_submission":kw["submitted_ns"]=r.now+1
 elif fault=="renewed_worker_deadline":kw["worker_deadline_ns"]=r.now+40*MS+1
 else:a=replace(a,participant_id="preview")
 assert not admit(r,a,**kw)
 assert r.s.channels["left"].last_committed_sequence<1
