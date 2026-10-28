"""Zero-lead body proofs use unchanged boundaries; no wait/extra physics/lease."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import hashlib,json,pickle,time
import pytest
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.model import SimulationProfile
from test_body_runtime import inputs,configuration
from test_body_pre_advance_retirement import cfg
from test_body_worker_fairness import setup
POLICY='completed_boundary_pipeline_v1'
PROFILE=Path(__file__).resolve().parents[1]/'profiles/normal-teleop-owner40-auxiliary-pipeline-v1-prospective.json'
def selected(cfg):
 raw=PROFILE.read_bytes();return replace(cfg,files=((str(PROFILE),hashlib.sha256(raw).hexdigest()),*cfg.files[1:]))
def owner(cfg):
 r,now=setup(selected(cfg),True);r._enforce=lambda _:None;return r,now

def test_zero_lead_auxiliary_preserves_source_deadline_and_one_period_worker_cap(cfg):
 r,now=owner(cfg)
 try:
  step=r.body._step_index;before=r.body.state.position.copy()
  r._schedule(now,auxiliary_only=True);p=r.pending;assert p.channel=='body'
  job=r.workers['body'].jobs[-1]
  assert p.snapshot.activation_step==step and p.snapshot.delay_s==job.payload['delay_s']==0.
  assert p.worker_deadline_ns==job.deadline_ns==now+40_000_000 and p.cutoff_ns==now+80_000_000
  assert p.deadlines=={'head':now+150_000_000}and set(job.payload['sources'])=={'head'}
  assert set(job.payload['references'])=={'left','right','head','torso','steering'}
  assert (r.body.state.position==before).all()
  r._schedule(now+1,auxiliary_only=True);assert len(r.workers['body'].jobs)==1
 finally:r.close()

def test_missing_tail_result_retires_before_first_physics_and_leaves_arm_slot(cfg,monkeypatch):
 import teleop_v2.body_runtime as module
 r,now=owner(cfg);r._schedule(now,auxiliary_only=True);old=r.pending;seen=[];advance=r.body.advance
 monkeypatch.setattr(module.time,'sleep',lambda _:pytest.fail('pipeline waited'))
 def stepping(*a,**kw):
  if not seen:seen.append((r.pending.channel,r.body._step_index))
  return advance(*a,**kw)
 r.body.advance=stepping
 try:
  r.step(now+1)
  assert seen==[('bilateral',0)]and r.body._step_index==20 and r.stats['substeps']==20
  assert r._late_workers=={'body':old.identity}
  assert any(e['kind']=='body_job_retired'and e['identity']==old.identity and e['reason']=='activation_missed'for e in r.events)
 finally:r.close()

def test_ready_tail_result_is_admitted_only_after_current_control_ingress(cfg,monkeypatch):
 import teleop_v2.body_runtime as module
 r,now=owner(cfg);r._schedule(now,auxiliary_only=True);old=r.pending;order=[];clock=[now+1000]
 def tick():clock[0]+=1000;return clock[0]
 monkeypatch.setattr(module.time,'monotonic_ns',tick)
 monkeypatch.setattr(module.time,'sleep',lambda _:pytest.fail('pipeline waited'))
 r.workers['body'].result=SimpleNamespace(identity=old.identity,materialize=lambda:'ready')
 def admit(result,when):
  order.append(('admit',r.body._step_index));assert order[0][0]=='ingress';r._retire('admitted');return True
 r._admit=admit
 try:
  r.step(owner_started_ns=now,control_ingress=lambda when:order.append(('ingress',r.body._step_index)))
  assert order[:2]==[('ingress',0),('admit',0)]and r.body._step_index==20
 finally:r.close()

def test_after_regular_arm_commit_tail_submits_only_body_at_completed_boundary(cfg):
 r,now=owner(cfg);original=r._poll;seen=[]
 def polling(when):
  if r.pending is not None and r.pending.snapshot.activation_step==r.body._step_index:
   seen.append(r.pending.channel);r.stats['arm_commits']['left']+=1;r._retire('admitted')
 r._poll=polling
 try:
  r.step(now+1)
  assert seen==['bilateral']and r.pending.channel=='body'
  assert r.pending.snapshot.activation_step==r.body._step_index==20 and r.pending.snapshot.delay_s==0.
  assert len(r.workers['left'].jobs)==len(r.workers['body'].jobs)==1
 finally:r.close()

@pytest.mark.parametrize('fence',['stop','focus_loss','calibration','r3_release','l3_release','source_proof_expiry','unchanged_arm_expiry','unchanged_arm_expiry_no_callback'])
def test_actual_current_ingress_and_original_enforcement_fence_tail(cfg,monkeypatch,fence):
 import teleop_v2.body_runtime as module
 from teleop_v2.actions import WirePresentation
 from teleop_v2.body_inputs import BodyControls
 from teleop_v2.domain import SourceTime
 from teleop_v2.body_head import HeadInput
 from test_body_runtime import OwnerRig
 from test_body_bilateral import Worker
 import numpy as np
 rig=OwnerRig(selected(cfg));r=rig.runtime
 try:
  rig.enable();rig.advance();ack=rig.send(rig.action('calibrate'));assert ack.accepted,ack.reason
  rig.heartbeat_inputs()
  def body(controls):
   rig.now+=1000
   return rig.send(rig.action('body',presented_frame=WirePresentation(rig.ref,rig.frame.presented_ns,rig.frame.valid_until_ns),body_controls=controls))
  neutral=BodyControls((0.,0.),(0.,0.),False,False)
  if fence in ('r3_release','l3_release'):
   assert body(neutral).accepted
   controls=(BodyControls((0.,0.),(0.,-1.),False,True)if fence=='r3_release'else BodyControls((0.,-1.),(0.,0.),True,False))
   assert body(controls).accepted
   intent=r._body_intent(rig.now);assert intent.torso_active if fence=='r3_release'else intent.base_active
  else:
   proof_end=rig.now+5000 if fence=='source_proof_expiry' else rig.now+1_000_000_000
   r.head.latest=HeadInput(SourceTime('xr',rig.now,rig.now,proof_end),r.head.stamp(),rig.frame,(0.,1.),(0.,0.,0.,1.))
  if fence.startswith('unchanged_arm_expiry'):
   from teleop_v2.motion import PolynomialTrajectory,PolynomialPhase
   from teleop_v2.body_polynomial_codec import encode
   ref=r.body._refs['left'];path=PolynomialTrajectory(.08,tuple((PolynomialPhase(.08,float(q),0.,0.,0.),)for q in ref.state.position))
   ref.commit(path,rig.now+5000,pursuit_budget_ns=80_000_000);r.body._bytes['left']=encode(path);r.body._revisions['left']+=1
  r.workers={n:Worker()for n in ('left','right','body')}
  r._schedule(rig.now,auxiliary_only=True);old=r.pending
  assert old is not None and old.channel=='body' and old.snapshot.delay_s==0
  class Result:
   identity=old.identity;error=None;deadline_ns=old.worker_deadline_ns
   started_ns=old.submitted_ns;finished_ns=old.submitted_ns+1
   def materialize(self):return self
   @property
   def payload(self):pytest.fail('fenced tail reached numerical admission')
  r.workers['body'].result=Result()
  arms=r.body.state.position[:14].copy();commits=r.stats['commits'];steps=r.stats['substeps'];clock=[rig.now+10_000];ingressed=[]
  def tick():clock[0]+=1000;return clock[0]
  monkeypatch.setattr(module.time,'monotonic_ns',tick)
  monkeypatch.setattr(module.time,'sleep',lambda _:pytest.fail('pipeline waited'))
  def ingress(when):
   if ingressed:return
   ingressed.append(when);rig.now=when
   if fence=='stop':assert rig.send(rig.action('stop')).accepted
   elif fence=='focus_loss':assert rig.state('focus',False).accepted
   elif fence=='calibration':assert rig.send(rig.action('calibrate')).accepted
   elif fence in ('r3_release','l3_release'):assert body(neutral).accepted
   elif fence=='source_proof_expiry':assert not old.sources['head'].valid(when,'xr')
   else:assert when>=r.body.deadline('left')
  if fence=='unchanged_arm_expiry_no_callback':
   r.step(now_ns=clock[0]);assert not ingressed
  else:
   r.step(owner_started_ns=clock[0],control_ingress=ingress);assert ingressed
  assert r.stats['commits']==commits and r.stats['substeps']==steps+20
  assert r.pending is None or r.pending.identity!=old.identity
  assert np.array_equal(r.body.state.position[:14],arms)
  assert all(r.body.mode(n)=='hold'for n in ('left','right','head','torso','steering'))
  assert not r._guard_latched,r._guard_latched
  retired=[e for e in r.events if e['kind']=='body_job_retired'and e['identity']==old.identity]
  assert len(retired)==1 and retired[0]['reason'] in ('authority_or_dependency_changed','result_time_or_authority','activation_reference_expired')
  if fence=='stop':assert rig.s.stop_latched
  if fence in ('r3_release','l3_release'):
   intent=r._body_intent(clock[0]);assert not intent.base_active and not intent.torso_active
 finally:rig.close()

@pytest.mark.parametrize('mutation',[None,False,True,1,'unknown'])
def test_policy_rejects_unrecognized_values(tmp_path,mutation):
 raw=json.loads(PROFILE.read_text());raw['body_auxiliary_submission_policy']=mutation
 p=tmp_path/'profile.json';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError,match='completed_boundary'):SimulationProfile.load(p)

@pytest.mark.parametrize('key,value',[('body_ordinary_coupling_policy',None),('candidate_idle_poll_policy',None),('executor_period_s',.03)])
def test_policy_requires_exact_nonblocking_independent40ms_profile(tmp_path,key,value):
 raw=json.loads(PROFILE.read_text());raw[key]=value;p=tmp_path/'profile.json';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError):SimulationProfile.load(p)

def test_profile_delta_is_exact_actual_parent():
 from teleop_v2.model import PROJECT
 p=PROJECT/'profiles/normal-teleop-owner40-independent-auxiliary-v1-prospective.json'
 assert hashlib.sha256(p.read_bytes()).hexdigest()=='688100ef89f83f83d92b1ac87dbc5267ab7ee20cc6a160bec9755cc16ed8bad5'
 old=json.loads(p.read_text());new=json.loads(PROFILE.read_text());assert new.pop('body_auxiliary_submission_policy')==POLICY;assert new==old

@pytest.mark.parametrize('release',[False,True])
def test_selected_pipeline_keeps_actual_atomic_arm_release_fence(cfg,release):
 from test_body_bilateral import test_actual_sole_owner_adopts_both_or_neither_at_exact_future_state
 test_actual_sole_owner_adopts_both_or_neither_at_exact_future_state(selected(cfg),release,True)

@pytest.fixture(scope='module')
def archived_body():
 from body_entry import load_configuration
 from teleop_v2.body_planning import planning_factory
 from teleop_v2.body_references import BodyReferences
 root=Path(__file__).resolve().parents[1]/'qualification/fixtures/auxiliary-tail-v1'
 index=json.loads((root/'index.json').read_text());p=root/index['parent_configuration'];raw=p.read_bytes();assert hashlib.sha256(raw).hexdigest()==index['parent_configuration_sha256']
 cfg=selected(load_configuration(p,json.loads(raw)['files'][0][0]));compute=planning_factory(cfg,'body');plant=cfg.plant();geometry=cfg.geometry(plant.model)
 return root,index,cfg,compute,plant,geometry

@pytest.mark.parametrize('identity',['body329','body434','body627','body729'])
@pytest.mark.parametrize('corruption',[None,'activation','arm_context','certificate'])
def test_archived_zero_lead_full_body_proof_and_exact_admission(archived_body,identity,corruption):
 from teleop_v2.body_references import BodyReferences
 from teleop_v2.body_groups import _predict_executor,GroupProfile
 from teleop_v2.motion import JointState
 import numpy as np
 root,index,cfg,compute,plant,geometry=archived_body;raw=(root/(identity+'.pickle')).read_bytes();assert hashlib.sha256(raw).hexdigest()==index['files'][identity+'.pickle']
 job=pickle.loads(raw);before=pickle.dumps(job,protocol=5);payload=dict(job.payload,delay_s=0.,deadline_ns=time.monotonic_ns()+500_000_000)
 result=compute(payload);assert result['accepted'],result;plans=result['plans'];assert all(len(p.complete_body.axes)==20 and p.certificate.accepted for p in plans)
 body=cfg.load()[1];contexts=payload['references'];now=payload['submitted_ns'];initial=JointState.create(np.concatenate([c.state.position for c in contexts.values()]))
 refs=BodyReferences(initial,body,plant.model.identity,proof_model_identity=geometry.proof_identity)
 for n,c in contexts.items():refs._refs[n]=_predict_executor(c,0.,now,GroupProfile(body,n));refs._bytes[n]=c.path_bytes
 snap=refs.snapshot(now,0.)
 if corruption=='activation':snap=replace(snap,activation_step=1)
 elif corruption=='arm_context':
  refs._refs['left'].state.position.flags.writeable=True;refs._refs['left'].state.position[0]+=.001
 elif corruption=='certificate':
  cert=replace(plans[0].certificate,accepted=False);plans=tuple(replace(p,certificate=cert)for p in plans)
 prepared=refs.prepare_many(plans,snap,now,payload['deadlines'])
 assert (prepared is not None)is(corruption is None)
 if prepared is not None:
  refs.adopt(prepared)
  assert all(refs.deadline(n)==payload['deadlines'][n]for n in payload['deadlines'])
  assert max(p.ordinary.duration for p in plans)<=.2
 assert pickle.dumps(job,protocol=5)==before and (root/(identity+'.pickle')).read_bytes()==raw


def test_body_only_commit_does_not_resubmit_an_unexecuted_tail(cfg):
 r,now=owner(cfg);offers=r._offers;r._offers=lambda when:{'body':offers(when)['body']};seen=[]
 def polling(when):
  if r.pending is not None and r.pending.snapshot.activation_step==r.body._step_index:
   seen.append(r.pending.channel);r._retire('admitted')
 r._poll=polling
 try:
  r.step(now+1)
  assert seen==['body']and r.pending is None and len(r.workers['body'].jobs)==1
 finally:r.close()
