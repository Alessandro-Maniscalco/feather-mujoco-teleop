"""R22 original-credit witness and bounded regular head/body service."""
import ast,hashlib,json,pickle
from pathlib import Path
from types import SimpleNamespace
import pytest
import teleop_v2.body_runtime as module
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.body_batch import GroupTarget
from test_body_arm_coverage_priority import configuration,owner
ROOT=Path(__file__).resolve().parents[1]
FIX=ROOT/"tests/fixtures/head-arm-balance-r22-v1"
def parent_schedule():
 b=(FIX/"schedule-parent-v1.py").read_bytes()
 assert hashlib.sha256(b).hexdigest()==json.loads((FIX/"index.json").read_text())["schedule_parent_sha256"]
 ns=dict(vars(module));exec(compile(b,"frozen680-schedule","exec"),ns);return ns["_schedule"]
def test_original_repeated_priority_has_no_intervening_head_service():
 b=(FIX/"credit-chains-v1.json").read_bytes()
 assert hashlib.sha256(b).hexdigest()==json.loads((FIX/"index.json").read_text())["credit_chains_sha256"]
 x=json.loads(b);assert x["repeat_without_head_service"]==92 and x["priorities"]==143
 assert x["examples"] and all(e["head_admissions_between"]==0 for e in x["examples"])
 assert all(a["submission"]["reference_snapshot_meta"]["delay_s"]==0 and a["retirement"]["reason"]=="activation_missed" for e in x["examples"]for a in e["auxiliary"])
@pytest.mark.parametrize("old",[True,False])
def test_consumed_priority_old_tail_replenishes_but_guard_changes_nothing_before_offers(configuration,old):
 r,now=owner(configuration);r._arm_coverage_priority_used=True;offers=r._offers;called=[]
 r._offers=lambda n:called.append(n)or offers(n)
 before=dict(r.last_submitted)
 try:
  (parent_schedule()if old else BodyRuntime._schedule)(r,now,auxiliary_only=True)
  if old:
   assert called and r.pending.channel=="body"and r.pending.snapshot.delay_s==0
   assert not r._arm_coverage_priority_used and len(r.workers["body"].jobs)==1
  else:
   assert called==[]and r.pending is None and r._arm_coverage_priority_used
   assert r.last_submitted==before and all(not w.jobs for w in r.workers.values())
 finally:r.close()
@pytest.mark.parametrize("auxiliary",[True,False])
def test_first_tail_and_regular_body_payloads_are_byte_exact_parent(configuration,auxiliary):
 # The archived zero-lead payload remains a legacy-policy witness; selected
 # finite head service now reserves the regular future activation window.
 r,now=owner(configuration,not auxiliary);r._arm_coverage_priority_used=not auxiliary
 start=dict(r.last_submitted)
 try:
  parent_schedule()(r,now,auxiliary_only=auxiliary);old=r.pending
  payload=pickle.dumps(r.workers["body"].jobs[-1].payload,protocol=5);deadline=old.worker_deadline_ns;cutoff=old.cutoff_ns
  r._retire("comparison");r._cursor=2;r.last_submitted=start;r._arm_coverage_priority_used=not auxiliary
  r._schedule(now,auxiliary_only=auxiliary)
  assert r.pending.channel=="body"and r.pending.snapshot.delay_s==(0. if auxiliary else .04)
  assert pickle.dumps(r.workers["body"].jobs[-1].payload,protocol=5)==payload
  assert r.pending.worker_deadline_ns==deadline and r.pending.cutoff_ns==cutoff
 finally:r.close()
@pytest.mark.parametrize("old",[True,False])
@pytest.mark.parametrize("tail",["late","refused"])
def test_sustained_demand_has_regular_body_service_despite_late_or_refused_tails(configuration,old,tail):
 r,now=owner(configuration);schedule=parent_schedule()if old else BodyRuntime._schedule
 r._cursor=0;regular=[];late=None;tail_offers=0
 submit=r.workers["body"].submit
 def offered(job):
  nonlocal tail_offers
  if job.payload["delay_s"]==0:
   tail_offers+=1
   if tail=="refused":return False
  return submit(job)
 r.workers["body"].submit=offered
 try:
  for slot in range(60):
   if late is not None:
    r.workers["body"].result=SimpleNamespace(identity=late);r._poll(now);late=None
   if r.pending is not None:
    assert r.pending.channel=="body"and r.pending.snapshot.delay_s==0.
    late=r.pending.identity;r._retire("activation_missed")
   schedule(r,now);assert r.pending is not None
   channel=r.pending.channel;regular.append(channel)
   if channel=="body":assert r.pending.snapshot.delay_s==.04
   r.pending.deferred_result=SimpleNamespace(identity=r.pending.identity)
   r._retire("admitted");r.supervisor.coupled_revision+=1
   if channel in ("left","right","bilateral"):schedule(r,now,auxiliary_only=True)
  if old and tail=="late":assert regular.count("body")==0
  elif not old:
   positions=[i for i,c in enumerate(regular)if c=="body"]
   assert len(positions)>=14 and max(b-a for a,b in zip(positions,positions[1:]))<=4
   assert tail_offers<=30
 finally:r.close()
@pytest.mark.parametrize("unavailable",["not_ready","refused"])
def test_no_false_replenishment_when_regular_body_cannot_submit(configuration,unavailable):
 r,now=owner(configuration);r._arm_coverage_priority_used=True
 worker=r.workers["body"];submit=worker.submit;ready=worker.ready
 if unavailable=="not_ready":worker.ready=SimpleNamespace(is_set=lambda:False)
 else:worker.submit=lambda _:False
 try:
  for _ in range(3):
   r._schedule(now);assert r.pending.channel=="bilateral"and r._arm_coverage_priority_used
   r._retire("admitted");r.supervisor.coupled_revision+=1
   r._schedule(now,auxiliary_only=True);assert r.pending is None and r._arm_coverage_priority_used
  worker.submit=submit;worker.ready=ready;r._schedule(now)
  assert r.pending.channel=="body"and r.pending.snapshot.delay_s==.04 and not r._arm_coverage_priority_used
 finally:r.close()
def test_context_revision_and_irrelevant_result_cannot_replenish_consumed_priority(configuration):
 r,now=owner(configuration);r._arm_coverage_priority_used=True
 try:
  r.supervisor.coupled_revision+=1;r._context=lambda:("changed-authority-context",)
  r.workers["body"].result=SimpleNamespace(identity="not-the-pending-body")
  r._poll(now);r._schedule(now,auxiliary_only=True)
  assert r.pending is None and r._arm_coverage_priority_used and not r.workers["body"].jobs
 finally:r.close()
def test_regular_park_remains_eligible_with_consumed_priority(configuration):
 from dataclasses import replace
 r,now=owner(replace(configuration,park_activation_cycles=4));r._arm_coverage_priority_used=True
 try:
  r.operations.phase="parking";r.operations.operation=SimpleNamespace(deadline_ns=now+20_000_000_000)
  r._offers=lambda _ : {"park":dict(targets={"head":GroupTarget("position",(0.,1.),.2)},deadlines={"head":now+20_000_000_000},sources={},frames={},intent=None,park_stage="head_torso")}
  r._schedule(now);assert r.pending.channel=="park"and r.pending.worker_deadline_ns==now+4*r.period_ns
  assert r._arm_coverage_priority_used
 finally:r.close()
def test_ordinary_parent_default_tail_is_preserved_without_finite_policy(configuration):
 r,now=owner(configuration,False)
 try:
  assert not r._arm_coverage_priority_used
  r._schedule(now,auxiliary_only=True);assert r.pending.channel=="body"and r.pending.snapshot.delay_s==0.
 finally:r.close()
