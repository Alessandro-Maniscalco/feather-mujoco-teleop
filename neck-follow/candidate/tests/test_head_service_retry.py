"""One bounded new proof after known head failure; same input never gains time."""
from types import SimpleNamespace
from dataclasses import replace
import pytest
from test_body_arm_coverage_priority import configuration
from test_head_sustained_progress import stale_head
from test_head_reference_retry import reference_refusal
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.body_inputs import BodyVelocity

def real_head_offers(r,p):
 original=r._offers;r.head.latest.frame=p.frames['head'];r._body_intent=lambda _:BodyVelocity(0.,0.,0.,False,False,None,0)
 def offers(now):
  peers=original(now);actual=BodyRuntime._offers(r,now);peers.pop('body',None)
  if 'body'in actual:peers['body']=actual['body']
  return peers
 r._offers=offers

def expired(configuration):
 r,now,p,z=stale_head(configuration);p.worker_deadline_ns=now-1000000;z.deadline_ns=p.worker_deadline_ns;z.started_ns=p.submitted_ns+1;z.finished_ns=now-1;z.error='expired_during_work';z.payload=None;r.head.latest.source=replace(r.head.latest.source,original_ns=p.sources['head'].original+1)
 real_head_offers(r,p)
 return r,now,p,z

def test_completed_expiry_is_retired_and_one_new_head_then_peer_returns(configuration):
 r,now,p,z=expired(configuration)
 try:
  assert not r._admit(z,now)and r.pending is None and r.stats['commits']==0 and r._head_retry is not None
  original_deadline=p.deadlines['head'];r._schedule(now);new=r.pending
  assert new.channel=='body'and new.fresh_head_retry and new.identity!=p.identity and new.worker_deadline_ns==now+40000000 and r._head_retry is None
  assert p.deadlines['head']==original_deadline and new.sources['head']is r.head.latest.source
  fail=SimpleNamespace(identity=new.identity,error='expired_during_work',deadline_ns=new.worker_deadline_ns,started_ns=now+1,finished_ns=new.worker_deadline_ns+1,payload=None)
  assert not r._admit(fail,fail.finished_ns)and r._head_retry is None
  r._schedule(fail.finished_ns+1);assert r.pending.channel=='bilateral'and not r.pending.fresh_head_retry
 finally:r.close()

@pytest.mark.parametrize('fault',['unknown_error','early_error','future_finish','wrong_deadline','before_submit','context','source_expired','cutoff','clock_proof','video','retry','legacy','not_new','unavailable_head'])
def test_completed_expiry_opportunity_requires_exact_known_outcome_and_live_original_fences(configuration,fault):
 r,now,p,z=expired(configuration)
 try:
  if fault=='unknown_error':z.error='worker_crashed'
  elif fault=='early_error':z.finished_ns=z.deadline_ns-1
  elif fault=='future_finish':z.finished_ns=now+1
  elif fault=='wrong_deadline':z.deadline_ns+=1
  elif fault=='before_submit':z.started_ns=p.submitted_ns-1
  elif fault=='context':p.context=('retired',)
  elif fault=='source_expired':p.deadlines['head']=now
  elif fault=='cutoff':p.cutoff_ns=now
  elif fault=='clock_proof':p.sources['head']=replace(p.sources['head'],proof_expires_ns=now-1)
  elif fault=='video':r.supervisor._execution_video_reason=lambda *_:'stale'
  elif fault=='retry':p.fresh_head_retry=True
  elif fault=='legacy':r.profile.raw['body_curve_search_policy']='arm_two_cycle_head_half_body_full_v1'
  elif fault=='not_new':r.head.latest.source=p.sources['head']
  else:r.head.available=lambda *_:False
  assert r._fresh_head_opportunity(p,z,now,worker_expired=True)is None
 finally:r.close()

@pytest.mark.parametrize('allow',[False,True])
def test_reference_failure_can_reprove_same_original_when_next_input_has_not_arrived(configuration,allow):
 r,now,p,z=reference_refusal(configuration);real_head_offers(r,p)
 try:
  source=p.sources['head'];r.head.latest.source=source;r.last_submitted['head']=source.original
  assert not r._admit(z,now)
  if not allow:r._head_retry=None
  r._schedule(now);new=r.pending
  assert new.channel==('body'if allow else'bilateral')
  if allow:
   assert new.fresh_head_retry and new.identity!=p.identity and new.sources['head']is source
   assert new.deadlines['head']==source.earliest_ns+200000000==p.deadlines['head']
   assert new.worker_deadline_ns==now+40000000 and new.cutoff_ns==p.cutoff_ns and r._head_retry is None
 finally:r.close()

@pytest.mark.parametrize('fault',['marker_expiry','context','source_unavailable','worker_busy','submit_refused','parent_cutoff'])
def test_same_original_reproof_cannot_wait_or_starve_available_peer(configuration,fault):
 r,now,p,z=reference_refusal(configuration);real_head_offers(r,p)
 try:
  r.head.latest.source=p.sources['head'];r.last_submitted['head']=p.sources['head'].original;assert not r._admit(z,now)
  if fault=='marker_expiry':now=r._head_retry[2]
  elif fault=='context':r._context=lambda:('new-authority',)
  elif fault=='source_unavailable':r.head.available=lambda *_:False
  elif fault=='worker_busy':r._late_workers['body']='known-busy'
  elif fault=='parent_cutoff':now=p.cutoff_ns-39999999
  else:r.workers['body'].submit=lambda _:False
  r._schedule(now);assert r.pending.channel=='bilateral'and r._head_retry is None
 finally:r.close()

def test_same_original_cannot_enter_midcycle_new_input_only_lane(configuration):
 r,now,p,z=reference_refusal(configuration);real_head_offers(r,p)
 try:
  r.head.latest.source=p.sources['head'];r.last_submitted['head']=p.sources['head'].original;assert not r._admit(z,now)
  r._schedule(now,head_retry_steps=10);assert r.pending is None and r._head_retry is not None
 finally:r.close()
