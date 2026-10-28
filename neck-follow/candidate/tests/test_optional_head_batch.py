"""One job returns separately complete alternatives; every source law stays exact."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import hashlib,json
import pytest
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.model import SimulationProfile
from test_head_pipeline_selection import owner as old_owner
@pytest.fixture(scope='module')
def cfg():
 from teleop_v2.body_configuration import BodyConfiguration
 from teleop_v2.body_inputs import BodyInputPolicy
 root=Path(__file__).resolve().parents[1]
 raw=json.loads((root/'qualification/fixtures/head-pipeline-v1/configuration.json').read_text())
 raw['files']=tuple((str(root/'profiles'/Path(p).name),h)for p,h in raw['files'])
 for k in ('initial_qpos','park_position','root_errors'):raw[k]=tuple(raw[k])
 raw['controls']=BodyInputPolicy(**raw['controls'])
 return BodyConfiguration(**raw)

P=Path(__file__).resolve().parents[1]/"profiles/normal-teleop-owner40-optional-head-batch-v1-prospective.json"
def selected(cfg):return replace(cfg,files=((str(P),hashlib.sha256(P.read_bytes()).hexdigest()),*cfg.files[1:]))
def owner(cfg):
 r,now=old_owner(cfg);r.profile=selected(cfg).load()[0]
 return r,now

def test_one_regular_job_carries_body_and_two_complete_head_choices(cfg):
 r,now=owner(cfg);r._cursor=2
 try:
  r._schedule(now);p=r.pending;job=r.workers['left'].jobs[-1]
  assert p.channel=='bilateral'and set(p.sources)=={'left','right','torso','steering'}
  assert set(job.payload['targets'])=={'torso','steering'}
  assert p.optional_head['sources'].original==2 and p.optional_head['deadlines']==now+150_000_000
  assert job.payload['optional_head']==p.optional_head
  assert set(job.payload['references'])=={'left','right','head','torso','steering'}
  assert p.snapshot.delay_s==.04 and p.worker_deadline_ns==now+40_000_000
  assert len(r.workers['body'].jobs)==0
 finally:r.close()

def test_selected_profile_changes_only_the_two_scheduling_keys():
 parent=P.with_name('normal-teleop-owner40-head-pipeline-v1-prospective.json')
 assert hashlib.sha256(parent.read_bytes()).hexdigest()=='ec991764cdee26088a3ed6f37271e77a8dec9f76752cea6b5957fed3e7663fba'
 a=json.loads(parent.read_text());b=json.loads(P.read_text())
 assert {k:(a.get(k),b.get(k))for k in a.keys()|b.keys()if a.get(k)!=b.get(k)}=={'body_ordinary_coupling_policy':('independent_head_fair_v1','optional_head_complete_batch_v1'),'body_auxiliary_submission_policy':('completed_boundary_head_pipeline_v1',None)}

@pytest.mark.parametrize('key,value',[('body_auxiliary_submission_policy','completed_boundary_head_pipeline_v1'),('candidate_idle_poll_policy',None),('executor_period_s',.03)])
def test_incoherent_optional_policy_is_rejected(tmp_path,key,value):
 x=json.loads(P.read_text());x[key]=value;p=tmp_path/'bad.json';p.write_text(json.dumps(x))
 with pytest.raises(ValueError):SimulationProfile.load(p)

@pytest.mark.parametrize('isolated',[{'left'},{'right'}])
def test_true_failure_still_leaves_separate_fair_body_and_arm_slots(cfg,isolated):
 r,now=owner(cfg);r._isolated_arm_fallback=isolated
 try:
  r._schedule(now);assert r.pending.channel=='bilateral'and set(r.pending.sources)=={'left','right'}
  assert r.pending.optional_head is None
 finally:r.close()

def test_no_auxiliary_tail_is_submitted(cfg):
 r,now=owner(cfg)
 try:r._schedule(now,auxiliary_only=True);assert r.pending is None
 finally:r.close()


@pytest.mark.parametrize('lag_ms,fence',[(0,None),(59,None),(60,None),(61,None),(100,None),(0,'release'),(0,'stop'),(0,'focus'),(0,'expired'),(0,'certificate'),(0,'context')])
def test_real_complete_choice_atomic_adoption_and_original_head_bound(cfg,lag_ms,fence):
 import time,numpy as np,pinocchio as pin
 from teleop_v2.body_planning import planning_factory
 from teleop_v2.body_head import HeadInput
 from teleop_v2.domain import SourceTime,Intent
 from teleop_v2.mapping import Pose
 from test_body_runtime import OwnerRig
 from test_body_bilateral import Worker
 rrig=OwnerRig(selected(cfg));r=rrig.runtime
 try:
  rrig.enable();assert r.supervisor.calibrate('operator',r.supervisor.session_epoch,rrig.now)
  now=rrig.now;source=SourceTime('xr',now-50_000_000,now-50_000_000,now+1_000_000_000,now-50_000_000)
  r.head.latest=HeadInput(source,r.head.stamp(),rrig.frame,(.02,1.30),(0.,0.,0.,1.))
  measured=r.model.wrist_poses(r.last_observation.qpos)
  moved_q=r.last_observation.qpos.copy();moved_q[r.plant.body_qids[3]]+=.01;moved_q[r.plant.body_qids[10]]-=.01
  moved=r.model.wrist_poses(moved_q)
  for side in ('left','right'):
   g=measured[side];goal=Pose(tuple(g.translation),tuple(np.asarray(pin.Quaternion(g.rotation).coeffs()).ravel()))
   assert r.supervisor.grip(side,False,'operator',r.supervisor.session_epoch,now)
   assert r.supervisor.grip(side,True,'operator',r.supervisor.session_epoch,now)
   assert r.supervisor.begin_grab(side,'new-'+side,'operator',r.supervisor.stamp(side),goal,r.supervisor.channels[side].observation.sequence,now,geometry_qualified=True)
   g=moved[side];target=Pose(tuple(g.translation),tuple(np.asarray(pin.Quaternion(g.rotation).coeffs()).ravel()))
   assert r.supervisor.submit_intent(Intent(side,'operator',r.supervisor.stamp(side),1,SourceTime('xr',now,now,now+1_000_000_000,now),target,rrig.frame,'sim'),now)
  r.workers={n:Worker()for n in ('left','right','body')};r._schedule(now);pending=r.pending
  assert pending.channel=='bilateral'and pending.optional_head is not None
  compute=planning_factory(r.configuration,'left')
  payload=dict(r.workers['left'].jobs[-1].payload);payload['deadline_ns']=time.monotonic_ns()+500_000_000
  result=compute(payload)
  assert result['accepted']and result['head_plans']is not None,result
  assert {p.group for p in result['plans']}=={'left','right'}
  assert {p.group for p in result['head_plans']}=={'left','right','head'}
  assert result['plans'][0].complete_body is not result['head_plans'][0].complete_body
  assert all(len(p.complete_body.axes)==20 and p.certificate.accepted for branch in ('plans','head_plans')for p in result[branch])
  r.head.latest=replace(r.head.latest,source=SourceTime('xr',source.earliest_ns+lag_ms*1_000_000,source.latest_ns+lag_ms*1_000_000,source.proof_expires_ns,source.original+lag_ms*1_000_000),target=(.03,1.29))
  if fence=='release':r.supervisor.grip('right',False,'operator',r.supervisor.session_epoch,now)
  elif fence=='stop':r.supervisor.stop('test','operator',r.supervisor.session_epoch,now)
  elif fence=='focus':r.supervisor.set_health(focused=False,now_ns=now)
  elif fence=='expired':pending.deadlines['left']=now
  elif fence=='certificate':result['head_plans']=tuple(replace(p,certificate=replace(p.certificate,accepted=False))for p in result['head_plans'])
  elif fence=='context':pending.context=('old-context',)
  response=SimpleNamespace(identity=pending.identity,deadline_ns=pending.worker_deadline_ns,started_ns=now,finished_ns=now+1_000_000,error=None,payload=result)
  r.workers['left'].result=SimpleNamespace(identity=pending.identity,materialize=lambda:response)
  r.step(now)
  if fence:assert r.stats['arm_commits']=={'left':0,'right':0}
  else:
   assert r.stats['arm_commits']=={'left':1,'right':1}
   assert (r.committed_sources['head']is source)==(lag_ms<60)
   committed=next(e for e in r.events if e['kind']=='body_commit')
   assert committed['proof_variant']==('head_inclusive'if lag_ms<60 else'primary')
   assert all(r.committed_sources[g]is pending.sources[g]for g in ('left','right'))
 finally:rrig.close()


@pytest.fixture(scope='module')
def archived_compute(cfg):
 import pickle
 from teleop_v2.body_planning import planning_factory
 root=P.parents[1]/'qualification/fixtures/optional-head-batch-v1';index=json.loads((root/'index.json').read_text());raw=(root/'original-r12-bilateral265.pickle').read_bytes()
 assert hashlib.sha256(raw).hexdigest()==index['fixture_sha256']
 return planning_factory(selected(cfg),'left'),pickle.loads(raw)

@pytest.mark.parametrize('head_failure',['refuse','timeout','late'])
def test_optional_failure_keeps_primary_and_remaining_original_return_budget(archived_compute,monkeypatch,head_failure):
 import time,pickle
 from teleop_v2.body_batch import BodyBatchPlanner
 from teleop_v2.workers import _snapshot,Result
 compute,original=archived_compute;before=pickle.dumps(original,protocol=5);actual=BodyBatchPlanner.propose;calls=[]
 def bounded(self,*a,**kw):
  calls.append(kw['deadline_ns'])
  if len(calls)==1:return actual(self,*a,**kw)
  if head_failure=='timeout':raise TimeoutError('optional_only')
  if head_failure=='late':
   remaining=kw['deadline_ns']-time.monotonic_ns()
   if remaining>0:time.sleep(remaining/1e9)
  return None
 monkeypatch.setattr(BodyBatchPlanner,'propose',bounded)
 started=time.monotonic_ns();payload=dict(original,deadline_ns=started+40_000_000);result=compute(payload);finished=time.monotonic_ns()
 assert result['accepted']and result['head_plans']is None and len(calls)==2
 assert calls[1]<calls[0]==payload['deadline_ns'] and finished<payload['deadline_ns']
 assert set(p.group for p in result['plans'])=={'left','right','torso','steering'}
 assert all(len(p.complete_body.axes)==20 and p.certificate.accepted for p in result['plans'])
 encoded=_snapshot(Result('component',payload['deadline_ns'],started,finished,result,None))
 assert encoded and time.monotonic_ns()<payload['deadline_ns']
 assert pickle.dumps(original,protocol=5)==before
