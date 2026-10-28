"""Original R21 scheduling witnesses; no actual timing or G1 claim."""
from dataclasses import replace
from types import SimpleNamespace
from pathlib import Path
import ast,hashlib,json,pickle,time
import pytest
import teleop_v2.body_runtime as module
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.body_configuration import BodyConfiguration
from teleop_v2.body_inputs import BodyInputPolicy
from teleop_v2.body_groups import _predict_executor,GroupProfile
from teleop_v2.body_planning import planning_factory
from test_body_worker_fairness import setup
@pytest.fixture(scope='module')
def configuration():return selected_config()

ROOT=Path(__file__).resolve().parents[1]
FIX=ROOT/"tests/fixtures/shared-pause-r21-v1"
def selected_config():
 raw=json.loads((FIX/"configuration.json").read_text())
 raw["files"]=tuple((str(ROOT/"profiles"/Path(p).name),h)for p,h in raw["files"])
 for k in ("initial_qpos","park_position","root_errors"):raw[k]=tuple(raw[k])
 raw["controls"]=BodyInputPolicy(**raw["controls"])
 return BodyConfiguration(**raw)
def captured(name):
 idx=json.loads((FIX/"index.json").read_text());row=next(x for x in idx["fixtures"]if x["identity"]==name)
 b=(FIX/row["file"]).read_bytes();assert hashlib.sha256(b).hexdigest()==row["sha256"]
 return pickle.loads(b)
def original_schedule():
 b=(FIX/"schedule-original-v1.py").read_bytes()
 assert hashlib.sha256(b).hexdigest()==json.loads((FIX/"index.json").read_text())["original_schedule_sha256"]
 namespace=dict(vars(module));exec(compile(b,"frozen673-schedule","exec"),namespace)
 return namespace["_schedule"]
def replay(data,old=False):
 r=BodyRuntime(selected_config(),workers=False)
 p=data["original_body_job"].payload;now=p["submitted_ns"]
 for side,c in p["references"].items():
  r.body._refs[side]=_predict_executor(c,0.,now,GroupProfile(r.body_profile,side));r.body._bytes[side]=c.path_bytes
 r.body._now=-1;r.wheels._now=-1;r._cursor=2
 r.last_observation=SimpleNamespace(qpos=p["qpos"])
 arms={}
 for side,(receipt,i)in data["latest"].items():
  assert receipt<now
  arms[side]=dict(targets={},deadlines={side:i.source.earliest_ns+200_000_000},sources={side:i.source},
   frames={side:i.presented_frame},intent=i,ordinary_s=min(.2,(i.source.earliest_ns+200_000_000-now-r.period_ns)/1e9))
 body={k:p[k]for k in ("targets","deadlines","sources","frames")};body["intent"]=None
 offers={**arms,"body":body}
 r._offers=lambda _: {n:{**v,**{k:dict(v[k])for k in ("targets","deadlines","sources","frames")}}for n,v in offers.items()}
 from test_body_bilateral import Worker
 r.workers={n:Worker()for n in ("left","right","body")}
 r.supervisor.register_submitted_batch=lambda *a:None
 r.supervisor.register_submitted_candidate=lambda *a:None
 (original_schedule()if old else BodyRuntime._schedule)(r,now)
 return r,now
@pytest.mark.parametrize("name",["body:379","body:987"])
def test_original_slot_is_reproduced_and_repair_uses_exact_available_arm_sources(name):
 data=captured(name)
 for old in (True,False):
  r,now=replay(data,old)
  try:
   p=r.pending;assert p.channel==("body"if old else"bilateral")
   if old:continue
   assert p.worker_deadline_ns==now+40_000_000 and p.snapshot.activation_step==20
   assert p.cutoff_ns==min(now+80_000_000,*p.deadlines.values())
   assert p.snapshot.delay_s==.04
   for i in p.intents:
    assert i is data["latest"][i.channel][1]
    assert p.sources[i.channel] is i.source and p.frames[i.channel] is i.presented_frame
   payload=r.workers["left"].jobs[-1].payload
   assert payload["targets"]=={} and set(payload["references"])=={"left","right","head","torso","steering"}
   assert all(payload["references"][g].pursuit_budget_ns==data["original_body_job"].payload["references"][g].pursuit_budget_ns for g in ("left","right"))
  finally:r.close()
@pytest.mark.parametrize("name",["body:379","body:987"])
def test_original_earlier_slot_has_a_complete_bilateral_proof_within_unchanged_worker_cap(name):
 data=captured(name);r,now=replay(data)
 try:
  payload=r.workers["left"].jobs[-1].payload;compute=planning_factory(r.configuration,"left")
  started=time.monotonic_ns();answer=compute({**payload,"deadline_ns":started+40_000_000});elapsed=time.monotonic_ns()-started
  assert answer["accepted"],answer
  assert elapsed<40_000_000
  assert {p.group for p in answer["plans"]}=={"left","right"}
  assert all(p.certificate.accepted and len(p.complete_body.axes)==20 for p in answer["plans"])
  assert answer["plans"][0].complete_body is answer["plans"][1].complete_body
 finally:r.close()
def owner(configuration,selected=True):
 r,now=setup(configuration,True)
 r.profile.raw.pop("body_arm_offer_policy",None)
 r.profile.raw["body_ordinary_coupling_policy"]="independent_head_fair_v1"
 if selected:r.profile.raw["body_arm_offer_policy"]="finite_original_lease_v1"
 r._cursor=2
 return r,now
@pytest.mark.parametrize("selected",[False,True])
def test_old_selection_keeps_body_first_and_selected_hold_gets_one_opportunity(configuration,selected):
 r,now=owner(configuration,selected)
 try:
  r._schedule(now);assert r.pending.channel==("bilateral"if selected else"body")
  if selected:
   r.pending.deferred_result=SimpleNamespace(identity=r.pending.identity);r._retire("worker_refused")
   r._schedule(now);assert r.pending.channel=="body"
 finally:r.close()
@pytest.mark.parametrize("profile,budget,deadline_delta,priority",[
 ("55",80_000_000,110_000_000,False),
 ("55",79_999_999,200_000_000,True),
 ("55",200_000_000,109_999_999,True),
 ("55",200_000_000,110_000_000,False),
 ("50",80_000_000,100_000_000,False),
 ("50",200_000_000,99_999_999,True)])
def test_priority_uses_exact_two_cycle_coverage_and_both_absolute_and_progress_bounds(configuration,profile,budget,deadline_delta,priority):
 r,now=owner(configuration)
 if profile=="50":
  from teleop_v2.model import SimulationProfile
  r.profile=SimulationProfile.load(ROOT/"profiles/normal-teleop-owner40-finite-arm-lease-v1-prospective.json")
 try:
  for side in ("left","right"):
   z=r.body._refs[side];z.mode="pursuit";z.pursuit_budget_ns=budget;z.deadline_ns=now+deadline_delta
  r._schedule(now);assert r.pending.channel==("bilateral"if priority else"body")
 finally:r.close()
@pytest.mark.parametrize("retire",["admitted","worker_refused","result_time_or_authority","admission_rejected","activation_missed"])
def test_one_priority_cannot_repeat_after_failure_or_success(configuration,retire):
 r,now=owner(configuration)
 try:
  r._schedule(now);assert r.pending.channel=="bilateral"
  r.pending.deferred_result=SimpleNamespace(identity=r.pending.identity);r._retire(retire)
  r._schedule(now);assert r.pending.channel=="body"
 finally:r.close()
def test_sustained_arm_demand_cannot_starve_head_and_body_opportunities(configuration):
 r,now=owner(configuration);seen=[]
 try:
  r._cursor=0
  for _ in range(90):
   r._schedule(now);seen.append(r.pending.channel)
   r.supervisor.coupled_revision+=1
   r.pending.deferred_result=SimpleNamespace(identity=r.pending.identity);r._retire("admitted")
  assert seen==["bilateral","bilateral","body"]*30
 finally:r.close()
@pytest.mark.parametrize("role",["left","right"])
def test_busy_arm_role_cannot_block_the_available_peer_or_body(configuration,role):
 r,now=owner(configuration)
 try:
  r._late_workers[role]="unchanged-late-identity"
  r._schedule(now);assert r.pending.channel==("right"if role=="left"else"bilateral")
  r.pending.deferred_result=SimpleNamespace(identity=r.pending.identity);r._retire("admitted")
  r._schedule(now);assert r.pending.channel=="body"
  assert r._late_workers=={role:"unchanged-late-identity"}
 finally:r.close()
def test_unavailable_arms_cannot_consume_a_priority_or_delay_body(configuration):
 r,now=owner(configuration)
 try:
  r._late_workers={"left":"old-left","right":"old-right"}
  r._schedule(now);assert r.pending.channel=="body" and r._arm_coverage_priority_used is False
 finally:r.close()
def test_local_park_never_uses_coverage_priority(configuration):
 from teleop_v2.body_batch import GroupTarget
 r,now=owner(replace(configuration,park_activation_cycles=4))
 try:
  r.operations.phase="parking";r.operations.operation=SimpleNamespace(deadline_ns=now+20_000_000_000)
  r._offers=lambda _ : {"park":dict(targets={"head":GroupTarget("position",(0.,1.),.2)},deadlines={"head":now+20_000_000_000},sources={},frames={},intent=None,park_stage="head_torso")}
  r._schedule(now);assert r.pending.channel=="park" and r._arm_coverage_priority_used is False
  assert r.pending.worker_deadline_ns==now+4*r.period_ns
 finally:r.close()
