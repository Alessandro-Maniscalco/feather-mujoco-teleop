"""Finite original arm leases retain complete proofs and original owner authority."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import hashlib,json,time
import numpy as np
import pinocchio as pin
import pytest
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.body_planning import planning_factory
from teleop_v2.domain import Intent,SourceTime
from teleop_v2.mapping import Pose
from teleop_v2.model import SimulationProfile
from teleop_v2.workers import Result
from test_optional_head_batch import cfg
from test_body_runtime import OwnerRig
from test_body_bilateral import Worker
ROOT=Path(__file__).resolve().parents[1]
PROFILE=ROOT/'profiles/normal-teleop-owner40-finite-arm-lease-v1-prospective.json'
def selected(cfg):return replace(cfg,files=((str(PROFILE),hashlib.sha256(PROFILE.read_bytes()).hexdigest()),*cfg.files[1:]))
def rigged(cfg,*,proof_expiry=None,age_ns=0):
 rig=OwnerRig(selected(cfg));r=rig.runtime;rig.enable();assert rig.s.calibrate('operator',rig.s.session_epoch,rig.now)
 now=rig.now;poses=r.model.wrist_poses(r.last_observation.qpos)
 moved=r.last_observation.qpos.copy();moved[r.plant.body_qids[3]]+=.01;moved[r.plant.body_qids[10]]-=.01;targets=r.model.wrist_poses(moved)
 for side in ('left','right'):
  now=rig.now
  g=poses[side];pose=Pose(tuple(g.translation),tuple(np.asarray(pin.Quaternion(g.rotation).coeffs()).ravel()))
  assert rig.s.grip(side,False,'operator',rig.s.session_epoch,now);assert rig.s.grip(side,True,'operator',rig.s.session_epoch,now)
  assert rig.s.begin_grab(side,'new-'+side,'operator',rig.s.stamp(side),pose,rig.s.channels[side].observation.sequence,now,geometry_qualified=True)
  assert rig.state('grip',True,side).accepted
 for side in ('left','right'):
  assert rig.state('tracking',True,side).accepted
 now=rig.now
 for side in ('left','right'):
  g=targets[side];target=Pose(tuple(g.translation),tuple(np.asarray(pin.Quaternion(g.rotation).coeffs()).ravel()))
  source=SourceTime('xr',now-age_ns,now-age_ns,now+(proof_expiry or 1_000_000_000),now-age_ns)
  assert rig.s.submit_intent(Intent(side,'operator',rig.s.stamp(side),1,source,target,rig.frame,'sim'),now)
 r.workers={n:Worker() for n in ('left','right','body')}
 return rig,now


def test_exact_parent_delta_preserves_all_numeric_limits():
 p=PROFILE.with_name("normal-teleop-owner40-optional-head-batch-v1-prospective.json")
 assert hashlib.sha256(p.read_bytes()).hexdigest()=="1823a6fc4d8a48506df4d8f9585e317e2936ce730df35fc8ba80f24081647040"
 a=json.loads(p.read_text());b=json.loads(PROFILE.read_text())
 assert {k:v for k,v in b.items()if k not in a or a[k]!=v}=={"body_arm_offer_policy":"finite_original_lease_v1","body_ordinary_coupling_policy":"independent_head_fair_v1","body_auxiliary_submission_policy":"completed_boundary_head_pipeline_v1"}
 assert set(a)-set(b)==set()

@pytest.mark.parametrize("key,value",[("body_arm_offer_policy",True),("body_arm_offer_policy","unknown"),("body_ordinary_coupling_policy","optional_head_complete_batch_v1"),("body_auxiliary_submission_policy",None),("executor_period_s",.03)])
def test_incoherent_modifier_refuses(tmp_path,key,value):
 d=json.loads(PROFILE.read_text());d[key]=value;p=tmp_path/"bad.json";p.write_text(json.dumps(d))
 with pytest.raises(ValueError):SimulationProfile.load(p)

@pytest.mark.parametrize("fence",[None,"stop","release","focus","clock","changed_source","late_worker","certificate","simultaneous","proof_expiry"])
def test_short_complete_arm_graph_keeps_current_authority_and_atomic_activation(cfg,monkeypatch,fence):
 import teleop_v2.body_runtime as module
 rig,now=rigged(cfg,age_ns=129_000_000,proof_expiry=44_000_000 if fence=="proof_expiry"else None);r=rig.runtime
 try:
  r._schedule(now);p=r.pending;assert p.channel=="bilateral"
  assert p.snapshot.activation_step==20 and p.snapshot.delay_s==.04 and p.cutoff_ns==min(p.deadlines.values())
  assert p.worker_deadline_ns==now+40_000_000 and p.deadlines["left"]<=now+71_000_000
  compute=planning_factory(r.configuration,"left");answer=compute({**r.workers["left"].jobs[-1].payload,"deadline_ns":time.monotonic_ns()+500_000_000});assert answer["accepted"],answer
  assert all(len(x.complete_body.axes)==20 and x.certificate.accepted for x in answer["plans"])
  if fence=="certificate":answer["plans"]=tuple(replace(x,certificate=replace(x.certificate,accepted=False))for x in answer["plans"])
  finished=p.worker_deadline_ns if fence=="late_worker"else now+1
  response=Result(p.identity,p.worker_deadline_ns,now,finished,answer,None)
  r.workers["left"].result=SimpleNamespace(identity=p.identity,materialize=lambda:response)
  clock=[now];seen=[];steps=r.stats["substeps"]
  def tick():
   clock[0]=max(clock[0]+1000,now+(45_000_000 if r.body._step_index==20 else r.body._step_index*2_000_000));return clock[0]
  monkeypatch.setattr(module.time,"monotonic_ns",tick);monkeypatch.setattr(module.time,"sleep",lambda _:pytest.fail("worker waited"))
  def ingress(when):
   seen.append(r.body._step_index)
   if fence in("stop","simultaneous"):rig.s.stop("current","operator",rig.s.session_epoch,when)
   if fence in("release","simultaneous"):rig.s.grip("right",False,"operator",rig.s.session_epoch,when)
   if fence in("focus","simultaneous"):rig.s.set_health(focused=False,now_ns=when)
   if fence in("clock","simultaneous"):rig.s.set_health(clock_valid=False,now_ns=when)
   if fence=="changed_source":
    old=rig.s.channels["left"].latest;fresh=replace(old,sequence=old.sequence+1,source=SourceTime("xr",when,when,when+1_000_000_000,when));assert rig.s.submit_intent(fresh,when)
   if fence=="proof_expiry":assert not p.sources["left"].valid(when,"xr")
  r.step(owner_started_ns=now,control_ingress=ingress)
  assert seen==[20]and r.stats["substeps"]==steps+20 and r.body._step_index==20
  assert not r._guard_latched
  assert r.stats["arm_commits"]==({"left":1,"right":1}if fence is None else{"left":0,"right":0})
  if fence is None:
   admitted=next(e["now_ns"]for e in r.events if e["kind"]=="body_commit"and e["identity"]==p.identity)
   assert r.body.deadline("left")==now+71_000_000
   assert r.body._refs["left"].pursuit_budget_ns==((now+71_000_000-admitted)//2_000_000)*2_000_000
 finally:rig.close()

@pytest.mark.parametrize("remaining,eligible",[(1_999_999,False),(2_000_000,True),(31_016_953,True)])
def test_offer_floor_is_one_finite_original_quantum(cfg,remaining,eligible):
 rig,now=rigged(cfg,age_ns=160_000_000-remaining);r=rig.runtime
 try:
  offers=r._offers(now);assert ("left"in offers)is eligible
  if eligible:assert offers["left"]["deadlines"]["left"]==now+40_000_000+remaining
 finally:rig.close()

def test_head_tail_and_genuine_late_role_remain_independent(cfg):
 from test_body_worker_fairness import setup
 r,now=setup(selected(cfg),True)
 try:
  r._schedule(now,auxiliary_only=True);p=r.pending;assert p.channel=="body"and p.snapshot.delay_s==0 and set(p.sources)=={"head"}
  r._retire("activation_missed");assert r._late_workers=={"body":p.identity}
  r._schedule(now);assert r.pending.channel=="bilateral";arm=r.pending;r._retire("activation_missed")
  r._schedule(now);assert r.pending.channel=="right"and len(r.workers["left"].jobs)==1
  r._retire("test_done");r.workers["left"].result=SimpleNamespace(identity=arm.identity);r._poll(now)
  assert "left"not in r._late_workers and "body"in r._late_workers
 finally:r.close()


@pytest.fixture(scope="module")
def captured_short_proof(cfg):
 import pickle
 f=ROOT/"tests/fixtures/finite-arm1053-v1";idx=json.loads((f/"index.json").read_text());raw=(f/"payload.pickle").read_bytes()
 assert hashlib.sha256(raw).hexdigest()==idx["payload_sha256"]
 assert hashlib.sha256(PROFILE.read_bytes()).hexdigest()==idx["profile_sha256"]
 payload=pickle.loads(raw);compute=planning_factory(selected(cfg),"left");began=time.monotonic_ns();answer=compute({**payload,"deadline_ns":began+40_000_000})
 assert answer["accepted"],answer
 assert all(len(x.complete_body.axes)==20 and x.certificate.accepted for x in answer["plans"])
 return payload,answer,selected(cfg)

@pytest.mark.parametrize("fence",[None,"absolute_source_expiry","finite_reference_brake","certificate"])
def test_exact_captured1053_complete_proof_activation_and_expiry(captured_short_proof,fence):
 from teleop_v2.body_references import BodyReferences
 from teleop_v2.body_groups import GroupProfile,_predict_executor
 from teleop_v2.motion import JointState
 payload,answer,c=captured_short_proof;plant=c.plant();geometry=c.geometry(plant.model);bp=c.load()[1];now=payload["submitted_ns"]
 refs=BodyReferences(JointState.create(np.concatenate([x.state.position for x in payload["references"].values()])),bp,plant.model.identity,proof_model_identity=geometry.proof_identity)
 for n,x in payload["references"].items():refs._refs[n]=_predict_executor(x,0.,now,GroupProfile(bp,n));refs._bytes[n]=x.path_bytes
 snapshot=refs.snapshot(now,.04);plans=answer["plans"]
 if fence=="finite_reference_brake":refs.brake("right")
 if fence=="certificate":plans=tuple(replace(x,certificate=replace(x.certificate,accepted=False))for x in plans)
 for k in range(20):refs.advance(now+k*2_000_000,boundary_ns=now+(k+1)*2_000_000)
 admission=payload["deadlines"]["left"]if fence=="absolute_source_expiry"else now+40_000_000
 prepared=refs.prepare_many(plans,snapshot,admission,payload["deadlines"])
 assert (prepared is not None)is(fence is None),refs.last_rejection
 if prepared is not None:
  refs.adopt(prepared);assert refs.deadline("left")==2116559114763273 and refs._refs["left"].pursuit_budget_ns==30_000_000


@pytest.mark.parametrize("old_policy",[False,True])
def test_old_long_cutoff_or_offer_floor_cannot_authorize_short_original_lease(cfg,old_policy):
 rig,now=rigged(cfg,age_ns=129_000_000);r=rig.runtime
 try:
  if old_policy:
   r.profile.raw.pop("body_arm_offer_policy");assert not {"left","right"}&set(r._offers(now))
  else:
   intent=rig.s.channels["left"].latest
   with pytest.raises(ValueError,match="Invalid original submitted candidate context"):
    rig.s.register_submitted_candidate("unsafe-long-cutoff",intent,r.tick_index+1,now+40_000_000,now+80_000_000,rig.s.coupled_revision,"context",now)
   r._schedule(now);assert r.pending.cutoff_ns==now+71_000_000 and r.pending.worker_deadline_ns==now+40_000_000
 finally:rig.close()
