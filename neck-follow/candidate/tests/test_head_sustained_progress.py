"""Finite head coverage, original source expiry and one fresh scheduling opportunity."""
from pathlib import Path
from dataclasses import replace
from types import SimpleNamespace
import json,hashlib,pickle,time
import numpy as np
import pytest
from teleop_v2.body_batch import BodyBatchPlanner,GroupTarget
from teleop_v2.body_groups import BodyReferenceContext,GroupProfile,reference_context,INDICES
from teleop_v2.motion import ReferenceExecutor,JointState
from teleop_v2.body_polynomial_codec import encode
from test_head_live_progress import saved,old_saved
from test_head_saturation_acceleration_fallback import restore
NEW='arm_two_cycle_head_full_body_full_v1'
OLD='arm_two_cycle_head_half_body_full_v1'
ROOT=Path(__file__).resolve().parents[1]
PROFILE=ROOT/'profiles/normal-teleop-owner40-work50-ceiling55-head-coverage-v1-prospective.json'
def progress(saved,policy,ordinary=.1,period=3,expire=None):
 f,body,g=saved;original,_,q=restore(f)
 contexts={n:BodyReferenceContext('hold',JointState.create(c.state.position),0.,0,None,None)for n,c in original.items()}
 initial=contexts['head'].state.position.copy();initial[0]=0.;r=ReferenceExecutor(initial,GroupProfile(body,'head'));pathbytes=None;planner=BodyBatchPlanner(g,body,search_policy=policy);now=1_000_000_000;rows=[]
 knots=[(0,0),(1.2,1.15),(3.6,1.15),(5.6,-1.15),(8,-1.15),(9,0),(12,0)]
 def yaw(t):
  for (a,x),(b,y)in zip(knots,knots[1:]):
   if t<=b:
    u=max(0.,(t-a)/(b-a));return float(np.clip(x+(y-x)*(35*u**4-84*u**5+70*u**6-20*u**7),-.6786784072777885,.6786784072777885))
 for cycle in range(300):
  target=(yaw(cycle*.04),1.361356816555577);plans=None
  if cycle%period==0 and(expire is None or cycle<expire):
   contexts['head']=reference_context(r,pathbytes)
   for n,c in contexts.items():q[g.qids[INDICES[n]]]=c.state.position
   plans=planner.propose(contexts,{'head':GroupTarget('position',target,ordinary)},q,submitted_ns=now,delay_s=.04,deadline_ns=time.monotonic_ns()+40_000_000)
  braking=0
  for step in range(20):r.advance(.002,now+(step+1)*2_000_000);braking+=r.mode=='braking'
  now+=40_000_000
  if plans:
   p=plans[0];assert p.certificate.accepted and len(p.complete_body.axes)==20
   r.commit(p.scheduled,now+round(ordinary*1e9),pursuit_budget_ns=round(p.ordinary.duration*1e9));pathbytes=encode(p.scheduled)
  rows.append(dict(cycle=cycle,target=target,position=r.state.position.copy(),mode=r.mode,braking=braking,accepted=plans is not None,ordinary=None if not plans else plans[0].ordinary.duration))
 return rows
@pytest.mark.parametrize('ordinary',[.1,.12])
def test_full_prefix_restores_both_holds_under_same_three_cycle_fair_service(saved,ordinary):
 old=progress(saved,OLD,ordinary);new=progress(saved,NEW,ordinary)
 def error(rows,a,b):return max(abs(x['position'][0]-x['target'][0])for x in rows if a<=x['cycle']*.04<b)
 assert error(old,7.5,8)>.002
 for a,b in ((3.1,3.6),(7.5,8),(11.5,12)):assert error(new,a,b)<=.002
 assert sum(x['braking']for x in new)<sum(x['braking']for x in old)
 assert all(x['ordinary']<=ordinary+1e-12 for x in new if x['accepted'])
@pytest.mark.parametrize('policy',[OLD,NEW])
def test_original_finite_source_expiry_still_ends_pursuit(saved,policy):
 rows=progress(saved,policy,expire=6);assert not any(x['accepted']for x in rows[6:]);assert rows[-1]['mode']=='hold'
def test_new_profile_is_exact_parent_plus_explicit_search_policy():
 parent=PROFILE.with_name('normal-teleop-owner40-work50-ceiling55-ordered-stream-v1-prospective.json');a=json.loads(parent.read_text());b=json.loads(PROFILE.read_text())
 assert {k:(a.get(k),b.get(k))for k in a.keys()|b.keys()if a.get(k)!=b.get(k)}=={'body_curve_search_policy':(OLD,NEW)}

from test_body_arm_coverage_priority import configuration,owner
from test_domain import Rig
from teleop_v2.body_runtime import BodyRuntime

def stale_head(configuration,selected=True):
 r,now=owner(configuration);r.profile.raw['body_curve_search_policy']=NEW if selected else OLD;r._arm_coverage_priority_used=True;r._schedule(now);assert r.pending.channel=='body'
 rig=Rig();rig.refresh(now);r.supervisor=rig.s;r.supervisor.source_clock_epoch='xr';r.supervisor.register_submitted_batch=lambda *_:None;r.supervisor.register_submitted_candidate=lambda *_:None;r._context=lambda:('same-authority',);p=r.pending;p.context=r._context();p.submitted_ns=now-30_000_000;p.worker_deadline_ns=now+10_000_000;p.cutoff_ns=now+50_000_000
 p.sources={'head':rig.time(now-70_000_000,epoch='xr')};p.deadlines={'head':now+130_000_000};p.frames={'head':rig.frame}
 r.head=SimpleNamespace(latest=SimpleNamespace(source=rig.time(now,epoch='xr'),orientation=(0.,.1,0.,.99),target=(.2,1.)),available=lambda *_:True)
 r._source_admission=lambda *_:False
 result=SimpleNamespace(identity=p.identity,error=None,deadline_ns=p.worker_deadline_ns,started_ns=p.submitted_ns,finished_ns=p.submitted_ns+8_000_000,payload={'accepted':True})
 return r,now,p,result
@pytest.mark.parametrize('selected',[False,True])
def test_valid_obsolete_head_gets_only_one_new_job_then_returns_to_arm_fairness(configuration,selected):
 r,now,p,z=stale_head(configuration,selected)
 try:
  assert not r._admit(z,now);assert (r._head_retry is not None)is selected
  r._schedule(now);new=r.pending
  assert new.channel==('body'if selected else'bilateral')
  if selected:
   assert new.fresh_head_retry and new.identity!=p.identity and new.submitted_ns==now
   assert new.snapshot.delay_s==.04 and new.worker_deadline_ns==now+40_000_000
   assert new.sources['head'].original==2 and new.deadlines['head']==now+150_000_000
   assert r._head_retry is None
   bad=SimpleNamespace(identity=new.identity,error=None,deadline_ns=new.worker_deadline_ns,started_ns=now,finished_ns=now+1,payload={'accepted':True})
   assert not r._admit(bad,now+2);assert r._head_retry is None
   r._schedule(now+3);assert r.pending.channel=='bilateral'and not r.pending.fresh_head_retry
  assert r.stats['commits']==0
 finally:r.close()
@pytest.mark.parametrize('fault',['worker_error','worker_deadline','numeric_refusal','context','expired','proof','video','not_new','retry'])
def test_opportunity_cannot_bypass_original_refusal_or_authority_bounds(configuration,fault):
 r,now,p,z=stale_head(configuration)
 try:
  if fault=='worker_error':z.error='expired_during_work'
  elif fault=='worker_deadline':z.finished_ns=z.deadline_ns
  elif fault=='numeric_refusal':z.payload={'accepted':False}
  elif fault=='context':p.context=('retired',)
  elif fault=='expired':p.deadlines['head']=now
  elif fault=='proof':p.sources['head']=replace(p.sources['head'],proof_expires_ns=now-1)
  elif fault=='video':r.supervisor._execution_video_reason=lambda *_:'stale'
  elif fault=='not_new':r.head.latest.source=p.sources['head']
  else:p.fresh_head_retry=True
  assert r._fresh_head_opportunity(p,z,now)is None
 finally:r.close()
@pytest.mark.parametrize('fault',['changed_context','opportunity_expired','busy_body','refused_body'])
def test_queued_opportunity_cannot_wait_for_or_starve_available_arm(configuration,fault):
 r,now,p,z=stale_head(configuration)
 try:
  assert not r._admit(z,now);assert r._head_retry is not None
  if fault=='changed_context':r._context=lambda:('new-authority',)
  elif fault=='opportunity_expired':now=r._head_retry[2]
  elif fault=='busy_body':r._late_workers['body']='old-body'
  else:r.workers['body'].submit=lambda _:False
  r._schedule(now);assert r.pending.channel=='bilateral'and r._head_retry is None
 finally:r.close()

@pytest.mark.parametrize('members',[('left',),('left','right'),('left','right','head')])
def test_arm_two_cycle_prefix_remains_byte_exact_under_new_head_policy(saved,members):
 from teleop_v2.body_polynomial_codec import encode
 f,body,g=saved;contexts,_,q=restore(f);targets={n:GroupTarget('position',tuple(float(x)for x in contexts[n].state.position),.16)for n in members};answers=[]
 for policy in (OLD,NEW):
  plans=BodyBatchPlanner(g,body,search_policy=policy).propose(contexts,targets,q,submitted_ns=f['submitted_ns'],delay_s=.04,deadline_ns=time.monotonic_ns()+40_000_000);assert plans is not None
  answers.append({p.group:p for p in plans})
 for side in set(members)&{'left','right'}:
  assert answers[0][side].ordinary.duration==answers[1][side].ordinary.duration==.08
  assert encode(answers[0][side].ordinary)==encode(answers[1][side].ordinary)
 if 'head'not in members:assert encode(next(iter(answers[0].values())).complete_body)==encode(next(iter(answers[1].values())).complete_body)

@pytest.fixture(scope='module')
def original_current():
 from teleop_v2.body_configuration import BodyConfiguration
 from teleop_v2.body_inputs import BodyInputPolicy
 from teleop_v2.body_planning import planning_factory
 fix=ROOT/'tests/fixtures/head-sustained-current-v1';idx=json.loads((fix/'index.json').read_text());raw=(fix/'body-12.pickle').read_bytes();assert hashlib.sha256(raw).hexdigest()==idx['fixtures']['body-12.pickle'];job=pickle.loads(raw)
 raw=json.loads((fix/'configuration.json').read_text());raw['files']=tuple((str(ROOT/'profiles'/Path(p).name),h)for p,h in raw['files'])
 raw['files']=((str(PROFILE),hashlib.sha256(PROFILE.read_bytes()).hexdigest()),*raw['files'][1:])
 for k in ('initial_qpos','park_position','root_errors'):raw[k]=tuple(raw[k])
 from teleop_v2.body_inputs import BodyInputPolicy
 raw['controls']=BodyInputPolicy(**raw['controls']);cfg=BodyConfiguration(**raw);plant=cfg.plant();g=cfg.geometry(plant.model);compute=planning_factory(cfg,'body');answer=compute(dict(job.payload,deadline_ns=time.monotonic_ns()+40_000_000));assert answer['accepted']
 return cfg,plant,g,job,answer
@pytest.mark.parametrize('fault',[None,'expiry','step','context','certificate'])
def test_original_full_prefix_has_complete_exact_admission_and_original_deadline_fences(original_current,fault):
 from teleop_v2.body_references import BodyReferences
 from teleop_v2.body_groups import _predict_executor
 cfg,plant,g,job,answer=original_current;p=job.payload;profile=cfg.load()[1];contexts=p['references'];now=p['submitted_ns'];initial=JointState.create(np.concatenate([c.state.position for c in contexts.values()]));refs=BodyReferences(initial,profile,plant.model.identity,proof_model_identity=g.proof_identity)
 for n,c in contexts.items():refs._refs[n]=_predict_executor(c,0.,now,GroupProfile(profile,n));refs._bytes[n]=c.path_bytes
 snap=refs.snapshot(now,.04)
 for n,c in contexts.items():refs._refs[n]=_predict_executor(c,.04,now,GroupProfile(profile,n))
 refs._step_index=20;plans=answer['plans'];at=now+40_000_000;deadlines=dict(p['deadlines'])
 assert next(z for z in plans if z.group=='head').ordinary.duration==p['targets']['head'].ordinary_s
 if fault=='expiry':deadlines['head']=at
 elif fault=='step':refs._step_index+=1
 elif fault=='context':refs._refs['left'].state.position.flags.writeable=True;refs._refs['left'].state.position[0]+=.001
 elif fault=='certificate':plans=tuple(replace(z,certificate=replace(z.certificate,accepted=False))for z in plans)
 prepared=refs.prepare_many(plans,snap,at,deadlines);assert (prepared is not None)is(fault is None)
 if prepared is not None:
  refs.adopt(prepared);assert refs.deadline('head')==p['deadlines']['head']
  assert refs._refs['head'].pursuit_budget_ns<=p['deadlines']['head']-at

@pytest.mark.parametrize('fence',['stop','focus_loss','tracking_loss'])
def test_real_protocol_loss_withdraws_queued_fresh_opportunity(original_current,fence):
 from test_body_runtime import OwnerRig
 cfg,*_=original_current;rig=OwnerRig(cfg);r=rig.runtime
 try:
  rig.enable();rig.advance();assert rig.send(rig.action('calibrate')).accepted;rig.heartbeat_inputs()
  r._head_retry=(r._context(),'retired-head',rig.now+80_000_000)
  if fence=='stop':assert rig.send(rig.action('stop')).accepted
  elif fence=='focus_loss':assert rig.state('focus',False).accepted
  else:assert rig.state('tracking',False,'left').accepted
  r._enforce(rig.now);assert r._head_retry is None;r._schedule(rig.now)
  assert r.pending is None and r.stats['commits']==0
 finally:rig.close()
