"""A failed mixed batch gets one original-authority arm recovery before body."""
import json
from types import SimpleNamespace
import pytest
from teleop_v2.model import PROJECT,SimulationProfile
from test_body_runtime import configuration,inputs
from test_body_worker_fairness import setup
KEY="body_recovery_schedule_policy"
POLICY="one_independent_arm_first_then_fair_v1"
def owner(configuration,selected=True):
 r,now=setup(configuration,True)
 r.profile.raw["body_fallback_coupling_policy"]="independent_arms_v1"
 if selected:r.profile.raw[KEY]=POLICY
 return r,now
def fail_mixed(r,now,reason="result_time_or_authority",collected=True):
 r._schedule(now);assert r.pending.channel=="bilateral"and set(r.pending.sources)=={"left","right","head"}
 if collected:r.pending.deferred_result=SimpleNamespace(identity=r.pending.identity)
 r._retire(reason)
@pytest.mark.parametrize("selected",[False,True])
@pytest.mark.parametrize("reason",["worker_refused","result_time_or_authority","admission_rejected","activation_missed"])
def test_one_arm_recovery_precedes_body_and_preserves_source_and_forecasts(configuration,selected,reason):
 r,now=owner(configuration,selected)
 try:
  fail_mixed(r,now,reason);r._schedule(now+40_000_000)
  assert r.pending.channel==("bilateral"if selected else"body")
  if not selected:return
  p=r.pending;assert set(p.sources)=={"left","right"}and set(p.deadlines)=={"left","right"}
  assert all(x==now+200_000_000 for x in p.deadlines.values())
  assert all(x.original==1 for x in p.sources.values())
  payload=r.workers["left"].jobs[-1].payload
  assert payload["targets"]=={}and set(payload["references"])=={"left","right","head","torso","steering"}
  assert p.snapshot.activation_step==r.body._step_index+r.physics_steps
  r._retire("admitted");r._schedule(now+80_000_000)
  assert r.pending.channel=="body"and set(r.pending.sources)=={"head"}
  r._retire("admitted");r._schedule(now+120_000_000)
  assert r.pending.channel=="bilateral"and set(r.pending.sources)=={"left","right","head"}
 finally:r.close()
@pytest.mark.parametrize("reason",["worker_refused","result_time_or_authority","admission_rejected","activation_missed"])
def test_failed_arm_only_recovery_cannot_mint_another_credit_or_starve_body(configuration,reason):
 r,now=owner(configuration)
 try:
  fail_mixed(r,now);r._schedule(now);assert r.pending.channel=="bilateral"and set(r.pending.sources)=={"left","right"}
  r.pending.deferred_result=SimpleNamespace(identity=r.pending.identity);r._retire(reason);r._schedule(now)
  assert r.pending.channel=="body";r._retire("admitted");r._schedule(now)
  assert r.pending.channel=="left";r._retire("worker_refused");r._schedule(now)
  assert r.pending.channel=="right"
 finally:r.close()
def test_exact_late_pair_blocks_only_that_role_and_healthy_right_recovers_before_body(configuration):
 r,now=owner(configuration)
 try:
  fail_mixed(r,now,"activation_missed",False);late=r._late_workers["left"];r._schedule(now)
  assert r.pending.channel=="right"and set(r.pending.sources)=={"right"}and len(r.workers["left"].jobs)==1
  r._retire("admitted");r._schedule(now);assert r.pending.channel=="body"
  assert r._late_workers["left"]==late
 finally:r.close()
@pytest.mark.parametrize("fence",["authority_context","stop_generation","session_epoch","calibration_revision"])
def test_priority_credit_is_not_carried_across_context_changes(configuration,fence):
 r,now=owner(configuration)
 try:
  context=[("original",)];r._context=lambda:context[0]
  fail_mixed(r,now);context[0]=(fence,);r._schedule(now)
  assert r.pending.channel=="body"
 finally:r.close()
def test_missing_recovery_arm_cannot_delay_available_body(configuration):
 r,now=owner(configuration)
 try:
  fail_mixed(r,now);original=r._offers;r._offers=lambda t:{k:v for k,v in original(t).items()if k=="body"}
  r._schedule(now);assert r.pending.channel=="body"
  r._retire("admitted");r._offers=original;r._schedule(now)
  assert r.pending.channel=="left"
 finally:r.close()
@pytest.mark.parametrize("value",[None,False,True,1,"unknown"])
def test_recovery_policy_cannot_silently_select_an_unrecognized_rule(tmp_path,value):
 raw=json.loads((PROJECT/"profiles/normal-teleop-owner40-reserve80-longpoll-v1-prospective.json").read_text());raw[KEY]=value
 p=tmp_path/"profile.json";p.write_text(json.dumps(raw))
 with pytest.raises(ValueError,match="recovery_schedule"):SimulationProfile.load(p)
@pytest.mark.parametrize("independent",[False,True])
def test_recovery_requires_explicit_independent_coupling(tmp_path,independent):
 raw=json.loads((PROJECT/"profiles/normal-teleop-owner40-reserve80-longpoll-v1-prospective.json").read_text());raw[KEY]=POLICY
 if not independent:raw.pop("body_fallback_coupling_policy",None)
 p=tmp_path/"profile.json";p.write_text(json.dumps(raw))
 if independent:assert SimulationProfile.load(p).raw[KEY]==POLICY
 else:
  with pytest.raises(ValueError,match="recovery_schedule"):SimulationProfile.load(p)

@pytest.mark.parametrize("mutation",["healthy","stop","right_release","bad_certificate"])
def test_real40ms_owner_recovery_still_needs_full_proof_and_fresh_authority(configuration,tmp_path,mutation):
 import time
 import numpy as np
 import pinocchio as pin
 from teleop_v2.body_configuration import BodyConfiguration
 from teleop_v2.body_planning import planning_factory
 from teleop_v2.body_head import HeadInput
 from teleop_v2.domain import Intent,SourceTime
 from teleop_v2.mapping import Pose
 from test_body_runtime import OwnerRig
 from test_body_bilateral import Worker
 profile=json.loads((PROJECT/"profiles/normal-teleop-owner40-reserve80-longpoll-v1-prospective.json").read_text());profile[KEY]=POLICY
 path=tmp_path/"recovery.json";path.write_text(json.dumps(profile))
 cfg=BodyConfiguration.create(path,PROJECT/"profiles/body-motion-owner40-v070-prospective.json",configuration.files[2][0],configuration.initial_qpos,configuration.park_position,configuration.controls,arm_control_policy="ik_position_v1",park_activation_cycles=4,scheduling_policy="end_cycle_complete_batch_v1",enable_proof_policy="stationary_16ms_20ms_v1")
 rig=OwnerRig(cfg);r=rig.runtime
 try:
  rig.enable();assert r.supervisor.calibrate("operator",r.supervisor.session_epoch,rig.now)
  desired=r.last_observation.qpos.copy();desired[r.plant.body_qids[3]]+=.01;desired[r.plant.body_qids[10]]-=.01
  actual=r.model.wrist_poses(r.last_observation.qpos);target=r.model.wrist_poses(desired)
  for side in("left","right"):
   g=actual[side];q=tuple(np.asarray(pin.Quaternion(g.rotation).coeffs()).ravel());goal=Pose(tuple(g.translation),q)
   assert r.supervisor.grip(side,False,"operator",r.supervisor.session_epoch,rig.now)
   assert r.supervisor.grip(side,True,"operator",r.supervisor.session_epoch,rig.now)
   assert r.supervisor.begin_grab(side,"recovery-"+side,"operator",r.supervisor.stamp(side),goal,r.supervisor.channels[side].observation.sequence,rig.now,geometry_qualified=True)is not None
  def fresh(sequence):
   for side in("left","right"):
    g=target[side];goal=Pose(tuple(g.translation),tuple(np.asarray(pin.Quaternion(g.rotation).coeffs()).ravel()))
    source=SourceTime("xr",rig.now,rig.now,rig.now+1_000_000_000)
    assert r.supervisor.submit_intent(Intent(side,"operator",r.supervisor.stamp(side),sequence,source,goal,rig.frame,"sim"),rig.now)
   r.head.latest=HeadInput(source,r.head.stamp(),rig.frame,(0.,float(r.body.state.position[15]-.01)),(0.,0.,0.,1.))
  r.workers={name:Worker()for name in("left","right","body")}
  fresh(1);r._schedule(rig.now);assert set(r.pending.sources)=={"left","right","head"};r._retire("worker_refused")
  rig.refresh(rig.now+1000);fresh(2);r._schedule(rig.now);pending=r.pending
  assert pending.independent_recovery and pending.channel=="bilateral"and set(pending.sources)=={"left","right"}
  compute=planning_factory(cfg,"left");payload=dict(r.workers["left"].jobs[-1].payload);payload["deadline_ns"]=time.monotonic_ns()+500_000_000
  result=compute(payload);assert result["accepted"],result
  assert all(len(p.complete_body.axes)==20 and p.certificate.accepted for p in result["plans"])
  if mutation=="bad_certificate":
   from dataclasses import replace
   certificate=replace(result["plans"][0].certificate,accepted=False)
   result=dict(result,plans=tuple(replace(p,certificate=certificate)for p in result["plans"]))
  response=SimpleNamespace(identity=pending.identity,deadline_ns=pending.worker_deadline_ns,started_ns=rig.now,finished_ns=rig.now+1_000_000,error=None,payload=result)
  r.workers["left"].result=SimpleNamespace(identity=pending.identity,materialize=lambda:response)
  if mutation=="stop":assert rig.send(rig.action("stop")).accepted
  elif mutation=="right_release":assert r.supervisor.grip("right",False,"operator",r.supervisor.session_epoch,rig.now)
  # A fresh acquisition must follow the refresh; a duplicate original sample
  # correctly invalidates observation authority.
  r.step(rig.now+1000)
  assert not r._guard_latched and r.stats["arm_commits"]==({"left":0,"right":0}if mutation!="healthy"else{"left":1,"right":1}),[(e.get("kind"),e.get("identity"),e.get("reason"),e.get("now_ns"))for e in r.events if e.get("kind")in("body_job_retired","body_admission_rejected","body_poll")][-8:]+[(e.kind,e.channel,e.reason,e.time_ns)for e in r.supervisor.events[-8:]]
  if mutation=="stop":assert r.supervisor.stop_latched and r.pending is None
  elif mutation=="right_release":assert not r.supervisor.channels["right"].grabbed
  elif mutation=="bad_certificate":assert r.stats["rejections"]>0
  else:
   assert r._body_fallback and r._bilateral_cooldown==0
   rig.refresh(r.last_observation.sample_ns+1000);fresh(3);r._schedule(rig.now)
   assert r.pending.channel=="body"and set(r.pending.sources)=={"head"}
 finally:rig.close()

def test_acknowledged_local_park_scheduling_never_uses_an_arm_recovery_credit(configuration):
 from dataclasses import replace
 from teleop_v2.body_batch import GroupTarget
 r,now=owner(replace(configuration,park_activation_cycles=4))
 try:
  fail_mixed(r,now);assert r._arm_recovery is not None
  # Scheduling-only operation descriptor: actual admission/health/20s checks
  # remain separately covered by the real dispatcher/lifecycle controls.
  r.operations.phase="parking";r.operations.operation=SimpleNamespace(deadline_ns=now+20_000_000_000)
  r._offers=lambda _:{"park":dict(targets={"head":GroupTarget("position",(0.,1.),.2)},deadlines={"head":now+20_000_000_000},sources={},frames={},intent=None,park_stage="head_torso")}
  r._schedule(now);assert r.pending.channel=="park"and not r.pending.independent_recovery and r._arm_recovery is None
  assert r.pending.worker_deadline_ns==now+4*r.period_ns
  assert r.pending.deadlines["head"]==now+20_000_000_000
  r._retire("worker_refused");assert r._arm_recovery is None
 finally:r.close()
def test_recovery_policy_requires_the_complete_batch_configuration(configuration,tmp_path):
 import hashlib
 from dataclasses import replace
 raw=json.loads((PROJECT/"profiles/normal-teleop-owner40-reserve80-longpoll-v1-prospective.json").read_text());raw[KEY]=POLICY
 path=tmp_path/"profile.json";path.write_text(json.dumps(raw))
 cfg=replace(configuration,files=((str(path),hashlib.sha256(path.read_bytes()).hexdigest()),*configuration.files[1:]))
 with pytest.raises(ValueError,match="arm_recovery_requires_complete_batch"):cfg.load()
