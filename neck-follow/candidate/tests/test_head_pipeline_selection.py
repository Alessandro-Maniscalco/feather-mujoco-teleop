"""Complete source-bound regular drive/lift proof and independent head tail."""
from pathlib import Path
from dataclasses import replace
from types import SimpleNamespace
import hashlib,json,pickle,time
import pytest
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.body_batch import GroupTarget
from teleop_v2.model import SimulationProfile
from test_body_pre_advance_retirement import cfg
from test_body_runtime import inputs
from test_body_worker_fairness import setup
P=Path(__file__).resolve().parents[1]/'profiles/normal-teleop-owner40-head-pipeline-v1-prospective.json'
def selected(cfg):return replace(cfg,files=((str(P),hashlib.sha256(P.read_bytes()).hexdigest()),*cfg.files[1:]))
def owner(cfg):
 r,now=setup(selected(cfg),True);old=r._offers
 def offers(t):
  out=old(t);b=out['body']
  for group,value in (('torso',(.01,)),('steering',(0.,0.,0.))):
   b['targets'][group]=GroupTarget('velocity'if group=='torso'else'position',value,.1)
   b['deadlines'][group]=now+150_000_000;b['sources'][group]=SimpleNamespace(original=3);b['frames'][group]='body-frame'
  b.update(wheel_velocity=(1.,1.,1.),wheel_ordinary_s=.1)
  return out
 r._offers=offers;return r,now

def test_regular_pair_binds_drive_lift_and_original_sources_but_not_head(cfg):
 r,now=owner(cfg)
 try:
  r._schedule(now);p=r.pending;job=r.workers['left'].jobs[-1]
  assert p.channel=='bilateral'and set(p.sources)=={'left','right','steering','torso'}
  assert set(job.payload['targets'])=={'steering','torso'}and job.payload['wheel_velocity']==(1.,1.,1.)
  assert set(job.payload['references'])=={'left','right','head','torso','steering'}
  assert p.snapshot.delay_s==.04 and p.worker_deadline_ns==now+40_000_000
 finally:r.close()

def test_head_tail_has_no_duplicate_drive_or_lift_and_no_new_source_time(cfg):
 r,now=owner(cfg)
 try:
  r._schedule(now,auxiliary_only=True);p=r.pending;job=r.workers['body'].jobs[-1]
  assert set(p.sources)==set(p.deadlines)==set(job.payload['targets'])=={'head'}
  assert p.sources['head'].original==2 and p.deadlines['head']==now+150_000_000
  assert 'wheel_velocity'not in job.payload and 'wheel_ordinary_s'not in job.payload
  assert p.snapshot.delay_s==0 and p.worker_deadline_ns==now+40_000_000
 finally:r.close()

@pytest.mark.parametrize('isolated',[{'left'},{'right'}])
def test_numerical_failure_recovery_keeps_arm_proof_independent(cfg,isolated):
 r,now=owner(cfg);r._isolated_arm_fallback=isolated
 try:
  r._schedule(now);assert r.pending.channel=='bilateral'and set(r.pending.sources)=={'left','right'}
 finally:r.close()

@pytest.mark.parametrize('error,finished,accepted,expected',[(None,10,True,0),('expired_during_work',10,True,2),(None,40_000_000,True,2),(None,10,False,2)])
def test_only_current_numerically_successful_obsolete_pair_avoids_bad_solve_cooldown(cfg,error,finished,accepted,expected):
 r,now=owner(cfg)
 try:
  r._schedule(now);p=r.pending;r._source_admission=lambda *_:False
  result=SimpleNamespace(identity=p.identity,error=error,deadline_ns=p.worker_deadline_ns,started_ns=now,finished_ns=now+finished,payload={'accepted':accepted})
  assert not r._admit(result,now+20)
  assert r.pending is None and r.stats['commits']==0 and r._bilateral_cooldown==expected
  assert next(e for e in reversed(r.events)if e['kind']=='body_job_retired')['reason']=='result_time_or_authority'
 finally:r.close()

def test_profile_is_exact71e_parent_plus_two_explicit_policy_values():
 parent=P.with_name('normal-teleop-owner40-auxiliary-pipeline-v1-prospective.json')
 assert hashlib.sha256(parent.read_bytes()).hexdigest()=='71e7cedec333bad1ecf528314e2bb53f4f09b7f1c8580918ffab1ea8a114817f'
 a=json.loads(parent.read_text());b=json.loads(P.read_text())
 assert {k:(a.get(k),b.get(k))for k in a.keys()|b.keys()if a.get(k)!=b.get(k)}=={'body_ordinary_coupling_policy':('independent_auxiliary_fair_v1','independent_head_fair_v1'),'body_auxiliary_submission_policy':('completed_boundary_pipeline_v1','completed_boundary_head_pipeline_v1')}

@pytest.mark.parametrize('key,value',[('body_auxiliary_submission_policy','completed_boundary_pipeline_v1'),('candidate_idle_poll_policy',None),('executor_period_s',.03)])
def test_head_pipeline_rejects_incoherent_policy_combinations(tmp_path,key,value):
 x=json.loads(P.read_text());x[key]=value;p=tmp_path/'bad.json';p.write_text(json.dumps(x))
 with pytest.raises(ValueError):SimulationProfile.load(p)

@pytest.mark.parametrize('field,value',[('scheduling_policy','serialized_fair_v1'),('arm_control_policy','resolved_rate_v1')])
def test_configuration_requires_complete_batch_and_position_ik(cfg,field,value):
 with pytest.raises(ValueError):replace(selected(cfg),**{field:value}).load()

def test_head_coupling_without_matching_tail_is_rejected(tmp_path):
 x=json.loads(P.read_text());x.pop('body_auxiliary_submission_policy');p=tmp_path/'bad.json';p.write_text(json.dumps(x))
 with pytest.raises(ValueError):SimulationProfile.load(p)

@pytest.mark.parametrize('cause,expected',[('activation_reference_context',0),('group_certificate',2),('body_reference_origin',2)])
def test_exact_context_rejection_retries_fresh_pair_but_bad_graphs_still_isolate(cfg,cause,expected):
 r,now=owner(cfg)
 try:
  r._schedule(now);p=r.pending;r._source_admission=lambda *_:True
  r.validator.drift_valid=lambda *_:True
  r.body.last_rejection=cause;r.body.prepare_many=lambda *_:None
  plans=tuple(SimpleNamespace(group=g,certificate=object())for g in p.deadlines)
  result=SimpleNamespace(identity=p.identity,error=None,deadline_ns=p.worker_deadline_ns,started_ns=now,finished_ns=now+10,payload={'accepted':True,'plans':plans})
  assert not r._admit(result,now+20)and r.stats['commits']==0
  assert r._bilateral_cooldown==expected
 finally:r.close()

@pytest.mark.parametrize('release',[False,True])
def test_actual_atomic_arm_adoption_keeps_release_protection(cfg,release):
 from test_body_bilateral import test_actual_sole_owner_adopts_both_or_neither_at_exact_future_state
 test_actual_sole_owner_adopts_both_or_neither_at_exact_future_state(selected(cfg),release,True)

@pytest.fixture(scope='module')
def original_proofs():
 from body_entry import load_configuration
 from teleop_v2.body_planning import planning_factory
 root=Path(__file__).resolve().parents[1]/'qualification/fixtures/head-pipeline-v1';index=json.loads((root/'index.json').read_text());cp=root/'configuration.json'
 assert hashlib.sha256(cp.read_bytes()).hexdigest()==index['configuration_sha256']
 cfg=selected(load_configuration(cp,json.loads(cp.read_text())['files'][0][0]));plant=cfg.plant();geometry=cfg.geometry(plant.model)
 return root,index,cfg,plant,geometry,{s:planning_factory(cfg,s)for s in ('left','body')}

@pytest.mark.parametrize('name',['bilateral-225.pickle','bilateral-663.pickle','bilateral-947.pickle','body-662.pickle'])
@pytest.mark.parametrize('mutation',[None,'context','certificate','original_expiry'])
def test_original_same_input_whole_body_proof_and_admission(original_proofs,name,mutation):
 from teleop_v2.body_references import BodyReferences,ReferenceSnapshot
 from teleop_v2.body_groups import _predict_executor,GroupProfile,context_key
 from teleop_v2.motion import JointState
 import numpy as np
 root,index,cfg,plant,geometry,compute=original_proofs;raw=(root/name).read_bytes();assert hashlib.sha256(raw).hexdigest()==index['fixtures'][name]['sha256'];payload=pickle.loads(raw);before=pickle.dumps(payload,protocol=5)
 result=compute[index['fixtures'][name]['role']](dict(payload,deadline_ns=time.monotonic_ns()+500_000_000));assert result['accepted'],result
 plans=result['plans'];assert all(len(p.complete_body.axes)==20 and p.certificate.accepted and p.complete_body is plans[0].complete_body for p in plans)
 contexts=payload['references'];submitted=payload['submitted_ns'];delay=payload['delay_s'];body=cfg.load()[1];initial=JointState.create(np.concatenate([c.state.position for c in contexts.values()]));refs=BodyReferences(initial,body,plant.model.identity,proof_model_identity=geometry.proof_identity)
 for n,c in contexts.items():refs._refs[n]=_predict_executor(c,delay,submitted,GroupProfile(body,n));refs._bytes[n]=c.path_bytes
 refs._step_index=round(delay/.002);now=submitted+round(delay*1e9)
 snap=ReferenceSnapshot(refs.epoch,tuple(contexts.items()),tuple(refs._revisions.items()),submitted,delay,context_key(contexts,submitted,delay),refs._step_index)
 deadlines=dict(payload['deadlines'])
 if mutation=='context':
  refs._refs['left'].state.position.flags.writeable=True;refs._refs['left'].state.position[0]+=.001
 elif mutation=='certificate':plans=tuple(replace(p,certificate=replace(p.certificate,accepted=False))for p in plans)
 elif mutation=='original_expiry':deadlines[next(iter(deadlines))]=now
 prepared=refs.prepare_many(plans,snap,now,deadlines);assert (prepared is not None)is(mutation is None)
 if prepared is not None:refs.adopt(prepared);assert all(refs.deadline(g)==deadlines[g]for g in deadlines)
 assert pickle.dumps(payload,protocol=5)==before and (root/name).read_bytes()==raw


def test_true_numerical_pair_refusal_keeps_body_then_independent_left_right(cfg):
 r,now=owner(cfg)
 try:
  r._schedule(now);assert r.pending.channel=='bilateral';r._retire('worker_refused');assert r._arm_recovery is None
  r._schedule(now);assert r.pending.channel=='body';r._retire('admitted')
  r._schedule(now);assert r.pending.channel=='left'and set(r.pending.sources)=={'left'};r._retire('admitted')
  r._schedule(now);assert r.pending.channel=='right'and set(r.pending.sources)=={'right'}
 finally:r.close()

@pytest.mark.parametrize('fence',['stop','focus_loss','calibration','source_proof_expiry','unchanged_arm_expiry','unchanged_arm_expiry_no_callback'])
def test_selected_head_tail_genuine_current_ingress_fences(cfg,monkeypatch,fence):
 import test_body_auxiliary_pipeline as original
 monkeypatch.setattr(original,'PROFILE',P)
 original.test_actual_current_ingress_and_original_enforcement_fence_tail(cfg,monkeypatch,fence)

def test_obsolete_pair_retires_old_identity_and_submits_a_new_current_pair(cfg):
 r,now=owner(cfg)
 try:
  r._schedule(now);old=r.pending;r._source_admission=lambda *_:False
  result=SimpleNamespace(identity=old.identity,error=None,deadline_ns=old.worker_deadline_ns,started_ns=now,finished_ns=now+10,payload={'accepted':True})
  assert not r._admit(result,now+20)and r.stats['commits']==0
  offers=r._offers
  def current(t):
   out=offers(t)
   for side in ('left','right'):
    out[side]['intent']=SimpleNamespace(channel=side,stamp=side,sequence=2)
    out[side]['sources']={side:SimpleNamespace(original=4)}
   return out
  r._offers=current;r._schedule(now+30)
  assert r.pending.identity!=old.identity and r.pending.channel=='bilateral'
  assert tuple(i.sequence for i in r.pending.intents)==(2,2)
  assert set(r.pending.sources)=={'left','right'}and all(s.original==4 for s in r.pending.sources.values())
 finally:r.close()
