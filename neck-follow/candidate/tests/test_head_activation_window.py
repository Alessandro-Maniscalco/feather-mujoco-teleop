"""Exact original zero-lead failure, bounded regular service and complete proof fences."""
from pathlib import Path
from dataclasses import replace
from types import SimpleNamespace
import json,hashlib,pickle,time
import numpy as np
import pytest
import teleop_v2.body_runtime as module
from teleop_v2.body_runtime import BodyRuntime
from test_body_arm_coverage_priority import configuration,owner
ROOT=Path(__file__).resolve().parents[1]
FIX=ROOT/'tests/fixtures/head-activation-current-v1'
def original_schedule():
 raw=(FIX/'schedule-original.py').read_bytes();assert hashlib.sha256(raw).hexdigest()==json.loads((FIX/'join.json').read_text())['schedule_original_sha256']
 ns=dict(vars(module));exec(compile(raw,'exact-current713-schedule','exec'),ns);return ns['_schedule']
def original_job():
 idx=json.loads((FIX/'join.json').read_text());raw=(FIX/'body-7.pickle').read_bytes();assert hashlib.sha256(raw).hexdigest()==idx['fixtures']['body-7.pickle'];return pickle.loads(raw)
def test_exact_original_valid_result_finishes_after_irreversible_zero_lead_retirement():
 row=json.loads((FIX/'join.json').read_text())['rows'][0];job=original_job()
 assert row['identity']==job.identity=='body:7' and row['delay_s']==job.payload['delay_s']==0
 assert row['retire_lead_after_submission_ns']==4_254_473 and row['result_lead_after_submission_ns']==8_794_910
 assert row['retired']['reason']=='activation_missed' and row['accepted'] is True and row['error']is None
 assert row['submitted_ns']<row['retired']['observed_ns']<row['result_finished_ns']<row['worker_deadline_ns']<row['head_deadline_ns']
@pytest.mark.parametrize('old',[True,False])
def test_actual_scheduler_with_original4ms_gap_and8ms_result_cannot_buy_zero_lead_authority(configuration,old):
 r,now=owner(configuration);schedule=original_schedule()if old else BodyRuntime._schedule
 try:
  step=r.body._step_index;before=dict(r.last_submitted);schedule(r,now,auxiliary_only=True)
  if not old:
   assert r.pending is None and r.last_submitted==before and not r.workers['body'].jobs
   r._arm_coverage_priority_used=True;schedule(r,now);assert r.pending.channel=='body'and r.pending.snapshot.activation_step==step+20
   return
  pending=r.pending;assert pending.snapshot.activation_step==step
  # Exact original inter-cycle timing; no sleep and no actual owner session.
  r._poll(now+4_254_473);assert r.pending is pending
  r.body.advance(now+4_254_473,boundary_ns=now+6_254_473);assert r.body._step_index==step+1
  r.workers['body'].result=SimpleNamespace(identity=pending.identity,materialize=lambda:pytest.fail('past-boundary original materialized'))
  r._poll(now+8_794_910);assert r.pending is None and r.stats['commits']==0
  assert any(e['kind']=='body_job_retired'and e['reason']=='activation_missed'for e in r.events)
 finally:r.close()
def test_regular_selected_job_payload_is_exact_original_future_window_without_rewritten_source(configuration):
 r,now=owner(configuration);r._arm_coverage_priority_used=True
 try:
  original_schedule()(r,now);old=r.pending;raw=pickle.dumps(r.workers['body'].jobs[-1].payload,protocol=5)
  start=dict(r.last_submitted);r.pending.deferred_result=SimpleNamespace(identity=old.identity);r._retire('comparison');r._cursor=2;r._arm_coverage_priority_used=True
  # This scheduling fixture keeps identical original offers, as at submission.
  r._schedule(now);new=r.pending;payload=r.workers['body'].jobs[-1].payload
  assert new.channel=='body'and pickle.dumps(payload,protocol=5)==raw
  assert new.snapshot.delay_s==.04 and new.worker_deadline_ns==old.worker_deadline_ns==now+40_000_000
  assert new.cutoff_ns==old.cutoff_ns==now+80_000_000 and new.deadlines==old.deadlines and new.sources==old.sources
 finally:r.close()
@pytest.mark.parametrize('busy',['none','body','left','right'])
def test_no_tail_credit_replenishment_and_regular_fair_service_with_busy_roles(configuration,busy):
 r,now=owner(configuration);seen=[]
 if busy!='none':r._late_workers[busy]='original-late-job'
 try:
  for _ in range(30):
   r._schedule(now)
   if r.pending is None:break
   seen.append(r.pending.channel);r.pending.deferred_result=SimpleNamespace(identity=r.pending.identity);r._retire('admitted')
   used=r._arm_coverage_priority_used;r._schedule(now,auxiliary_only=True);assert r.pending is None and r._arm_coverage_priority_used==used
  assert seen
  if busy!='body':
   slots=[i for i,n in enumerate(seen)if n=='body'];assert len(slots)>=7 and max(np.diff(slots),default=0)<=4
  else:assert all(n!='body'for n in seen)and len(seen)==30
  if busy=='left':assert 'right'in seen
  if busy=='right':assert 'bilateral'in seen
 finally:r.close()
@pytest.fixture(scope='module')
def original_proof():
 from teleop_v2.body_configuration import BodyConfiguration
 from teleop_v2.body_inputs import BodyInputPolicy
 from teleop_v2.body_planning import planning_factory
 raw=json.loads((FIX/'configuration.json').read_text());raw['files']=tuple((str(ROOT/'profiles'/Path(p).name),h)for p,h in raw['files'])
 for k in ('initial_qpos','park_position','root_errors'):raw[k]=tuple(raw[k])
 raw['controls']=BodyInputPolicy(**raw['controls']);cfg=BodyConfiguration(**raw);plant=cfg.plant();geometry=cfg.geometry(plant.model);job=original_job();answers={};compute=planning_factory(cfg,'body')
 for delay in (0.,.04):
  payload=dict(job.payload,delay_s=delay,deadline_ns=time.monotonic_ns()+40_000_000)
  answer=compute(payload);assert answer['accepted'],answer
  assert all(p.certificate.accepted and len(p.complete_body.axes)==20 for p in answer['plans'])
  answers[delay]=answer
 return cfg,plant,geometry,job,answers
@pytest.mark.parametrize('delay',[0.,.04])
@pytest.mark.parametrize('fault',[None,'past_step','changed_arm','certificate','expired','adopt_race'])
def test_exact_original_complete_proof_future_window_and_irreversible_fences(original_proof,delay,fault):
 from teleop_v2.body_references import BodyReferences
 from teleop_v2.body_groups import _predict_executor,GroupProfile
 from teleop_v2.motion import JointState
 cfg,plant,geometry,job,answers=original_proof;p=job.payload;profile=cfg.load()[1];now=p['submitted_ns'];contexts=p['references']
 initial=JointState.create(np.concatenate([c.state.position for c in contexts.values()]));refs=BodyReferences(initial,profile,plant.model.identity,proof_model_identity=geometry.proof_identity)
 for n,c in contexts.items():refs._refs[n]=_predict_executor(c,0.,now,GroupProfile(profile,n));refs._bytes[n]=c.path_bytes
 snap=refs.snapshot(now,delay)
 for n,c in contexts.items():refs._refs[n]=_predict_executor(c,delay,now,GroupProfile(profile,n))
 refs._step_index=round(delay/.002);plans=answers[delay]['plans'];deadlines=dict(p['deadlines']);at=now+round(delay*1e9)
 if fault=='past_step':refs._step_index+=1
 elif fault=='changed_arm':refs._refs['left'].state.position.flags.writeable=True;refs._refs['left'].state.position[0]+=.001
 elif fault=='certificate':plans=tuple(replace(z,certificate=replace(z.certificate,accepted=False))for z in plans)
 elif fault=='expired':deadlines['head']=at

 prepared=refs.prepare_many(plans,snap,at,deadlines)
 if fault=='adopt_race':
  assert prepared is not None;refs._revisions['head']+=1
  with pytest.raises(ValueError,match='unchanged_prepared'):refs.adopt(prepared)
  return
 assert (prepared is not None)is(fault is None)
 if prepared is not None:
  refs.adopt(prepared);assert refs.deadline('head')==p['deadlines']['head']
  assert refs.mode('head')=='pursuit'and refs._step_index==round(delay/.002)
 assert hashlib.sha256((FIX/'body-7.pickle').read_bytes()).hexdigest()==json.loads((FIX/'join.json').read_text())['fixtures']['body-7.pickle']

@pytest.mark.parametrize('fence',['stop','focus_loss','tracking_loss','calibration','source_expiry'])
def test_selected_regular_head_submission_cannot_survive_real_protocol_fences(original_proof,fence):
 from test_body_runtime import OwnerRig
 from test_body_bilateral import Worker
 from teleop_v2.transport import ClockProof
 from teleop_v2.actions import WirePresentation
 cfg,*_=original_proof;rig=OwnerRig(cfg);r=rig.runtime
 try:
  rig.enable();rig.advance();ack=rig.send(rig.action('calibrate'));assert ack.accepted,ack.reason
  rig.heartbeat_inputs()
  if fence=='source_expiry':rig.proof=ClockProof('xr',0,0,rig.now,rig.now+5000,0)
  assert rig.send(rig.action('head',head_orientation=(0.,0.,0.,1.),presented_frame=WirePresentation(rig.ref,rig.frame.presented_ns,rig.frame.valid_until_ns))).accepted
  r.workers={n:Worker()for n in ('left','right','body')};r._cursor=2;r._arm_coverage_priority_used=True
  r._schedule(rig.now);pending=r.pending;assert pending is not None and pending.channel=='body'and pending.snapshot.delay_s==.04
  assert r._source_admission(pending,rig.now)
  if fence=='stop':assert rig.send(rig.action('stop')).accepted
  elif fence=='focus_loss':assert rig.state('focus',False).accepted
  elif fence=='tracking_loss':assert rig.state('tracking',False,'left').accepted
  elif fence=='calibration':assert rig.send(rig.action('calibrate')).accepted
  else:rig.now+=6000
  r._enforce(rig.now);assert not r._source_admission(pending,rig.now)
  class Result:
   identity=pending.identity;error=None;deadline_ns=pending.worker_deadline_ns;started_ns=pending.submitted_ns;finished_ns=pending.submitted_ns+1
   @property
   def payload(self):pytest.fail('fenced regular head reached numerical payload')
  assert not r._admit(Result(),rig.now);assert r.stats['commits']==0
  assert r.pending is None or r.pending.identity!=pending.identity
  assert r.body.mode('head')=='hold'
 finally:rig.close()
