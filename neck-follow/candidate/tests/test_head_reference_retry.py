"""Original body19 reference rejection and one bounded fresh-head scheduling turn."""
from pathlib import Path
from dataclasses import replace
from types import SimpleNamespace
import hashlib,json,pickle,time
import numpy as np
import pytest
import teleop_v2.body_runtime as module
from teleop_v2.body_runtime import BodyRuntime,PendingBodyJob
from teleop_v2.body_configuration import BodyConfiguration
from teleop_v2.body_inputs import BodyInputPolicy
from teleop_v2.body_groups import _predict_executor,GroupProfile
from test_body_arm_coverage_priority import configuration,owner
from test_head_sustained_progress import stale_head
from test_domain import Rig
ROOT=Path(__file__).resolve().parents[1];FIX=ROOT/'tests/fixtures/head-reference-retry-v1'
def captured(name):
 index=json.loads((FIX/'index.json').read_text());raw=(FIX/name).read_bytes();assert hashlib.sha256(raw).hexdigest()==index['files'][name]
 return pickle.loads(raw)
def reference_refusal(configuration):
 r,now,p,z=stale_head(configuration);r._source_admission=lambda *_:True;r.validator.drift_valid=lambda *_:True
 r.body.prepare_many=lambda *_:None;r.body.last_rejection='activation_reference_context'
 z.payload={'accepted':True,'plans':(SimpleNamespace(group='head',certificate=object()),)}
 return r,now,p,z
def test_exact_reference_refusal_gets_new_identity_and_finite_original_priority(configuration):
 r,now,p,z=reference_refusal(configuration)
 try:
  cutoff=p.cutoff_ns;old_deadline=p.deadlines['head'];assert not r._admit(z,now)
  assert r.pending is None and r.stats['commits']==0 and r._head_retry==(p.context,p.identity,old_deadline,p.sources['head'].original,cutoff)
  later=cutoff+691_505;r._schedule(later);new=r.pending
  assert new.channel=='body'and new.fresh_head_retry and new.identity!=p.identity and r._head_retry is None
  assert new.submitted_ns==later and new.worker_deadline_ns==later+40_000_000
  assert new.snapshot.delay_s==.04 and new.deadlines=={'head':now+150_000_000}
  assert p.cutoff_ns==cutoff and p.deadlines['head']==old_deadline
  # A rejected retry cannot grant another priority, so the next fair arm turn returns.
  z.identity=new.identity;z.deadline_ns=new.worker_deadline_ns;z.started_ns=later;z.finished_ns=later+1
  assert not r._admit(z,later+2)and r._head_retry is None
  r._schedule(later+3);assert r.pending.channel=='bilateral'
 finally:r.close()
@pytest.mark.parametrize('fault',['other_reason','retry','legacy','context','source_expired','cutoff','worker_error','worker_deadline','clock','video'])
def test_reference_opportunity_cannot_hide_other_refusal_or_renew_authority(configuration,fault):
 r,now,p,z=reference_refusal(configuration)
 try:
  if fault=='other_reason':r.body.last_rejection='activation_step'
  elif fault=='retry':p.fresh_head_retry=True
  elif fault=='legacy':r.profile.raw['body_curve_search_policy']='arm_two_cycle_head_half_body_full_v1'
  elif fault=='context':p.context=('retired',)
  elif fault=='source_expired':p.deadlines['head']=now
  elif fault=='cutoff':p.cutoff_ns=now
  elif fault=='worker_error':z.error='expired_during_work'
  elif fault=='worker_deadline':z.finished_ns=z.deadline_ns
  elif fault=='clock':p.sources['head']=replace(p.sources['head'],proof_expires_ns=now-1)
  else:r.supervisor._execution_video_reason=lambda *_:'stale'
  assert not r._admit(z,now)and r._head_retry is None and r.stats['commits']==0
 finally:r.close()
@pytest.mark.parametrize('fault',['expiry','context','busy','refusal'])
def test_waiting_priority_is_bounded_and_unavailable_head_cannot_block_arms(configuration,fault):
 r,now,p,z=reference_refusal(configuration)
 try:
  assert not r._admit(z,now)
  if fault=='expiry':now=p.deadlines['head']
  elif fault=='context':r._context=lambda:('changed',)
  elif fault=='busy':r._late_workers['body']='original-busy'
  else:r.workers['body'].submit=lambda _:False
  r._schedule(now);assert r._head_retry is None and r.pending.channel=='bilateral'
 finally:r.close()
def test_stale_source_retry_retains_old_cutoff_exact(configuration):
 r,now,p,z=stale_head(configuration)
 try:
  assert not r._admit(z,now);assert r._head_retry[2]==min(p.cutoff_ns,p.deadlines['head'])
 finally:r.close()
@pytest.fixture(scope='module')
def original():
 raw=json.loads((FIX/'configuration.json').read_text());raw['files']=tuple((str(ROOT/'profiles'/Path(p).name),h)for p,h in raw['files'])
 for key in ('initial_qpos','park_position','root_errors'):raw[key]=tuple(raw[key])
 raw['controls']=BodyInputPolicy(**raw['controls']);return BodyConfiguration(**raw),captured('job.pickle'),captured('result.pickle'),json.loads((FIX/'index.json').read_text())
def test_original_body19_proof_is_valid_but_reference_expiry_rejects_it(original):
 cfg,job,result,index=original;r=BodyRuntime(cfg,workers=False);p=job.payload;now=p['submitted_ns']
 try:
  assert job.identity==result.identity=='body:19'and result.error is None and result.payload['accepted']
  assert result.finished_ns<job.deadline_ns and set(p['sources'])=={'head'}
  assert index['retained_lease_left_at_submit_ns']==3_029_893
  for name,context in p['references'].items():
   r.body._refs[name]=_predict_executor(context,0.,now,GroupProfile(r.body_profile,name));r.body._bytes[name]=context.path_bytes
  r.body._now=-1
  r.body._revisions=dict(index['body19_submit']['reference_snapshot_meta']['revisions']);r.body._step_index=1080
  snapshot=r.body.snapshot(now,.04)
  at=index['first_rejection']['now_ns']
  physics=json.loads((FIX/'activation-physics.json').read_text())
  assert physics[0]['head_mode']=='braking'
  # The first measured interval already records expired-head braking; its
  # prospective wall boundary crosses the old deadline one quantum before
  # the submission-only forecast. Replay that original reference-mode edge.
  r.body.brake('head')
  for n,row in enumerate(physics):
   r.body.advance(row['original_ns'],boundary_ns=max(row['original_ns']+2_000_000,now+(n+1)*2_000_000))
   for axis,key in enumerate(('position','velocity','acceleration')):np.testing.assert_allclose(getattr(r.body.state,key),row['body_reference'][axis],rtol=0,atol=1e-12)
  assert r.body._step_index==1100 and r.body._revisions['head']==11
  assert r.body.prepare_many(result.payload['plans'],snapshot,at,p['deadlines'])is None
  assert r.body.last_rejection=='activation_reference_context'
  # Source itself remains valid; the rejection must not be weakened.
  assert at<p['deadlines']['head']and r.body._revisions['left']==r.body._revisions['right']==14
 finally:r.close()
def test_original_next_slot_is_after_old_cutoff_but_before_original_source_expiry(original,configuration):
 _,job,_,index=original;r,now,p,z=reference_refusal(configuration)
 try:
  shift=job.payload['submitted_ns']-p.submitted_ns
  p.submitted_ns=job.payload['submitted_ns'];p.worker_deadline_ns=job.deadline_ns;p.cutoff_ns=p.submitted_ns+80_000_000;p.deadlines['head']=job.payload['deadlines']['head']
  at=index['first_rejection']['now_ns'];p.sources['head']=replace(p.sources['head'],earliest_ns=job.payload['sources']['head'].earliest_ns,latest_ns=job.payload['sources']['head'].latest_ns,proof_expires_ns=at+1_000_000_000)
  r.head.available=lambda *_:True;r.supervisor._execution_video_reason=lambda *_:None;z.started_ns=p.submitted_ns;z.finished_ns=p.submitted_ns+1;z.deadline_ns=p.worker_deadline_ns
  assert not r._admit(z,at);next_slot=index['next_scheduling_ns']
  assert next_slot-p.cutoff_ns==691_505 and next_slot<p.deadlines['head']
  r.body._now=-1;r.wheels.now=-1
  r._schedule(next_slot);assert r.pending.fresh_head_retry and r.pending.submitted_ns==next_slot
 finally:r.close()

@pytest.mark.parametrize('steps',[1,2,10,19])
def test_midcycle_job_has_nonzero_exact_cycle_boundary_and_unchanged_worker_cap(configuration,steps):
 r,now,p,z=reference_refusal(configuration)
 try:
  assert not r._admit(z,now);r.head.latest.source=replace(r.head.latest.source,original_ns=p.sources['head'].original+1)
  before=r.body._step_index;r._schedule(now,head_retry_steps=steps);new=r.pending
  assert new.fresh_head_retry and new.snapshot.activation_step==before+steps
  assert new.snapshot.delay_s==steps*.002 and new.worker_deadline_ns==now+40_000_000
  assert set(new.sources)=={'head'}and r._head_retry is None
  jobs=len(r.workers['body'].jobs);r._schedule(now+1,head_retry_steps=steps);assert len(r.workers['body'].jobs)==jobs
  new.deferred_result=SimpleNamespace(identity=new.identity);r._retire('admission_rejected')
  r._schedule(now+2);assert r.pending.channel=='bilateral'and not r.pending.fresh_head_retry
 finally:r.close()
@pytest.mark.parametrize('fault',['zero','full_cycle','negative','fractional','bool','not_new','old_token','expired','context','busy','refused','legacy','auxiliary'])
def test_midcycle_seam_cannot_resurrect_or_steal_other_work(configuration,fault):
 r,now,p,z=reference_refusal(configuration)
 try:
  assert not r._admit(z,now);r.head.latest.source=replace(r.head.latest.source,original_ns=p.sources['head'].original+1);steps=10;aux=False
  if fault=='zero':steps=0
  elif fault=='full_cycle':steps=r.physics_steps
  elif fault=='negative':steps=-1
  elif fault=='fractional':steps=1.5
  elif fault=='bool':steps=True
  elif fault=='not_new':r.head.latest.source=replace(r.head.latest.source,original_ns=p.sources['head'].original)
  elif fault=='old_token':r._head_retry=r._head_retry[:3]
  elif fault=='expired':now=r._head_retry[2]
  elif fault=='context':r._context=lambda:('changed',)
  elif fault=='busy':r._late_workers['body']='original-busy'
  elif fault=='refused':r.workers['body'].submit=lambda _:False
  elif fault=='legacy':r.profile.raw['body_curve_search_policy']='arm_two_cycle_head_half_body_full_v1'
  else:aux=True
  r._schedule(now,head_retry_steps=steps,auxiliary_only=aux);assert r.pending is None
 finally:r.close()
@pytest.mark.parametrize('steps',[1,10])
def test_midcycle_activation_miss_retires_before_any_later_physics(configuration,steps):
 r,now,p,z=reference_refusal(configuration)
 try:
  assert not r._admit(z,now);r.head.latest.source=replace(r.head.latest.source,original_ns=p.sources['head'].original+1)
  r._schedule(now,head_retry_steps=steps);new=r.pending;r.body._step_index=new.snapshot.activation_step+1
  r._poll(now+25_000_000);assert r.pending is None and r.stats['commits']==0
  assert r._head_retry is None and r._late_workers['body']==new.identity
 finally:r.close()
def test_original_midcycle_fresh_full_proof_admits_before200ms_without_old_plan_adoption(original):
 from teleop_v2.body_planning import planning_factory
 from teleop_v2.body_batch import GroupTarget
 from teleop_v2.head_follow import gaze
 from teleop_v2.transport import ClockProof
 cfg,job,old_result,index=original;r=BodyRuntime(cfg,workers=False);payload=job.payload;submitted=payload['submitted_ns']
 middle=json.loads((FIX/'midcycle-original.json').read_text());first,latest=middle['actions'];now=first['received_ns'];proof=ClockProof(**middle['clock_proof'])
 try:
  r.body._now=-1
  for name,context in payload['references'].items():
   r.body._refs[name]=_predict_executor(context,0.,submitted,GroupProfile(r.body_profile,name));r.body._bytes[name]=context.path_bytes
  r.body._revisions=dict(index['body19_submit']['reference_snapshot_meta']['revisions']);r.body._step_index=1080
  r.body.brake('head')
  oldphysics=json.loads((FIX/'activation-physics.json').read_text())
  for n,row in enumerate(oldphysics):r.body.advance(row['original_ns'],boundary_ns=max(row['original_ns']+2_000_000,submitted+(n+1)*2_000_000))
  prefix=[row for row in middle['physics']if row['original_ns']<now]
  for row in prefix:r.body.advance(row['original_ns'],boundary_ns=max(row['original_ns']+2_000_000,index['next_cycle_start_ns']+(row['physics_revision']-3120)*2_000_000))
  remaining=20-len(prefix);assert remaining==11 and r.body._step_index==1109
  original_source=payload['sources']['head'];source=proof.map(first['wire']['source_time_ns'],now)
  orientation=tuple(first['wire']['payload']['orientation']);old_orientation=index['body19_submit']['command_values'][0][1][0]
  target=(payload['targets']['head'].values[0]+gaze(orientation)[0]-gaze(old_orientation)[0],payload['targets']['head'].values[1])
  r._context=lambda:('original-authority',);r._head_retry=(r._context(),'body:19',payload['deadlines']['head'],original_source.original)
  r.head=SimpleNamespace(latest=SimpleNamespace(source=source,orientation=orientation,target=target),available=lambda *_:True)
  deadline=source.earliest_ns+200_000_000
  offer=dict(targets={'head':GroupTarget('position',target,min(.2,(deadline-now-40_000_000)/1e9))},sources={'head':source},deadlines={'head':deadline},frames={'head':first['wire']['payload']['presented_frame']},intent=None)
  r._offers=lambda _: {'body':{key:dict(value)if isinstance(value,dict)else value for key,value in offer.items()}}
  from test_body_bilateral import Worker
  r.workers={n:Worker()for n in('left','right','body')};r.last_observation=SimpleNamespace(qpos=np.array(prefix[-1]['qpos']))
  r.wheels.now=-1;r._schedule(now,head_retry_steps=remaining);new=r.pending
  assert new.fresh_head_retry and new.identity!='body:19'and new.snapshot.activation_step==1120
  work=r.workers['body'].jobs[-1];compute=planning_factory(cfg,'body');start=time.monotonic_ns();answer=compute({**work.payload,'deadline_ns':start+40_000_000});elapsed=time.monotonic_ns()-start
  assert answer['accepted'],answer
  assert elapsed<40_000_000 and set(z.group for z in answer['plans'])=={'head'}
  assert all(z.certificate.accepted and len(z.complete_body.axes)==20 for z in answer['plans'])
  # Replay every original remaining reference quantum. The new job cannot
  # authorize before this exact boundary, even if its result is ready earlier.
  for row in middle['physics'][len(prefix):]:
   r.body.advance(row['original_ns'],boundary_ns=max(row['original_ns']+2_000_000,index['next_cycle_start_ns']+(row['physics_revision']-3120)*2_000_000))
  at=index['next_scheduling_ns'];assert now+elapsed<at
  prepared=r.body.prepare_many(answer['plans'],new.snapshot,at,new.deadlines);assert prepared is not None,r.body.last_rejection
  newer=proof.map(latest['wire']['source_time_ns'],latest['received_ns']);lag=newer.latest_ns-source.earliest_ns
  assert lag<=60_000_000 and source.upper_age(at)<200_000_000 and source.valid(at,proof.clock_epoch)
  r.body.adopt(prepared);assert r.body.deadline('head')==deadline and r.body._revisions['head']==12
  assert at-index['previous_commit']['now_ns']==178_409_215<200_000_000
  assert old_result.payload['accepted']and index['gap_ns']==285_866_211
  print(json.dumps({'original_fresh_head_replay':{'head_source_original_ns':source.original,'activation_step':new.snapshot.activation_step,'activation_lead_ns':round(new.snapshot.delay_s*1e9),'worker_cap_ns':new.worker_deadline_ns-new.submitted_ns,'private_compute_elapsed_ns':elapsed,'source_lag_ns':lag,'original_source_deadline_ns':deadline,'head_commit_gap_ns':at-index['previous_commit']['now_ns'],'formal_timing':False,'admission':False}}))
 finally:r.close()

def test_real_owner_cycle_reproves_same_original_at_regular_final_boundary(original,monkeypatch):
 from test_body_runtime import OwnerRig
 from test_body_bilateral import Worker
 from teleop_v2.actions import WirePresentation
 cfg,*_=original;rig=OwnerRig(cfg);r=rig.runtime
 try:
  rig.enable();rig.advance();assert rig.send(rig.action('calibrate')).accepted;rig.heartbeat_inputs()
  presentation=WirePresentation(rig.ref,rig.frame.presented_ns,rig.frame.valid_until_ns)
  assert rig.send(rig.action('head',head_orientation=(0.,0.,0.,1.),presented_frame=presentation)).accepted
  source=r.head.latest.source;r.last_submitted['head']=source.original
  r._head_retry=(r._context(),'body:19',rig.now+150_000_000,source.original,rig.now+80_000_000)
  r.workers={n:Worker()for n in('left','right','body')};start=rig.now;step=r.body._step_index;enforce=r._enforce;injected=[]
  def ingress_and_enforce(now):
   if now>=start+18_000_000 and not injected:
    rig.now=now
    assert rig.send(rig.action('head',head_orientation=(0.,0.,.1,.99498743710662),presented_frame=presentation)).accepted
    injected.append(now)
   enforce(now)
  monkeypatch.setattr(r,'_enforce',ingress_and_enforce)
  r.step(start)
  assert injected and len(r.workers['body'].jobs)==1 and r.pending.fresh_head_retry
  assert r.pending.sources['head']is source and r.pending.snapshot.activation_step==step+20
  assert r.pending.snapshot.delay_s==.04 and r.pending.worker_deadline_ns-r.pending.submitted_ns==40_000_000
  assert r.stats['commits']==0 and r._head_retry is None and not r._guard_latched
 finally:rig.close()

@pytest.mark.parametrize('fence',['input','feedback'])
def test_live_midcycle_offer_stall_resamples_before_authorizing_next_interval(original,monkeypatch,fence):
 from test_body_runtime import OwnerRig
 from teleop_v2.actions import WirePresentation
 from teleop_v2.motion import PolynomialTrajectory,PolynomialPhase
 cfg,*_=original;rig=OwnerRig(cfg);r=rig.runtime
 class InspectedInterval(Exception):pass
 try:
  rig.enable();rig.advance();assert rig.send(rig.action('calibrate')).accepted;rig.heartbeat_inputs()
  presentation=WirePresentation(rig.ref,rig.frame.presented_ns,rig.frame.valid_until_ns)
  assert rig.send(rig.action('head',head_orientation=(0.,0.,0.,1.),presented_frame=presentation)).accepted
  r.last_submitted['head']=r.head.latest.source.original
  r._head_retry=(r._context(),'body:19',rig.now+150_000_000,r.head.latest.source.original)
  start=rig.now;clock=[start];stalled=[];enforces=[];enforce=r._enforce;schedule=r._schedule;advance=r.body.advance
  # Virtual monotonic time exercises the non-explicit LIVE branch without
  # sleeping, a formal owner, or synthesizing a new acquisition as a renewal.
  monkeypatch.setattr(module,'time',SimpleNamespace(monotonic_ns=lambda:clock[0],thread_time_ns=time.thread_time_ns))
  observe=r.plant.observe
  monkeypatch.setattr(r.plant,'observe',lambda now_ns=None:observe(clock[0]if now_ns is None else now_ns))
  physical_advance=r.plant.advance_interval
  def virtual_measurement(*args):
   physical_advance(*args)
   # Same explicit-clock observation adaptation used by BodyRuntime.step.
   return r.plant._body_observation(observe(clock[0]))
  monkeypatch.setattr(r.plant,'advance_interval',virtual_measurement)
  def health(_):
   if not stalled:clock[0]+=2_000_000
  def guarded(now):
   enforces.append(now);enforce(now)
  def slow_offer(now,**kwargs):
   if kwargs.get('head_retry_steps')is None:return schedule(now,**kwargs)
   if stalled:return
   if fence=='input':
    r.head.latest=replace(r.head.latest,source=replace(r.head.latest.source,earliest_ns=now-195_000_000,latest_ns=now-195_000_000))
   else:
    for channel in r.supervisor.channels.values():
     observation=channel.observation;source=replace(observation.field_times[0],earliest_ns=now-245_000_000,latest_ns=now-245_000_000)
     channel.observation=replace(observation,field_times=(source,)*3)
   ref=r.body._refs['head'];flat=PolynomialTrajectory(.2,tuple((PolynomialPhase(.2,float(x),0.,0.,0.),)for x in ref.state.position))
   ref.commit(flat,now+100_000_000,pursuit_budget_ns=100_000_000)
   stalled.append(now);clock[0]+=12_000_000
  def inspect(now,**kwargs):
   if not stalled:return advance(now,**kwargs)
   assert now==clock[0]and enforces[-1]==now and now>stalled[0]
   assert r.body.mode('head')!='pursuit'
   if fence=='input':assert not r.head.available(r.head.latest,now)
   else:assert any(r.supervisor._feedback_reason(side,now)for side in('left','right'))
   raise InspectedInterval
  monkeypatch.setattr(r,'_enforce',guarded);monkeypatch.setattr(r,'_schedule',slow_offer);monkeypatch.setattr(r.body,'advance',inspect)
  with pytest.raises(InspectedInterval):r.step(health_ingress=health)
  assert r.stats['commits']==0
 finally:rig.close()
