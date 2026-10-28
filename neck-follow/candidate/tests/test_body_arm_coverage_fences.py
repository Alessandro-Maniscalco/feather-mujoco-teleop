"""Priority preference never bypasses original admission or removal fences."""
from dataclasses import replace
from types import SimpleNamespace
import time
import pytest
from teleop_v2.body_head import HeadInput
from teleop_v2.body_planning import planning_factory
from teleop_v2.domain import SourceTime
from test_body_arm_coverage_priority import selected_config
import test_finite_arm_lease as finite

@pytest.mark.parametrize("fence",[None,"stop","release","fault","clock","source80","certificate"])
def test_priority_submission_still_needs_complete_original_admission(monkeypatch,fence):
 cfg=selected_config();monkeypatch.setattr(finite,"selected",lambda c:c)
 rig,now=finite.rigged(cfg,age_ns=81_000_000 if fence=="source80"else 0);r=rig.runtime
 try:
  source=rig.s.channels["left"].latest.source
  r.head.latest=HeadInput(source,r.head.stamp(),rig.frame,(.02,1.30),(0.,0.,0.,1.))
  r._cursor=2;r._schedule(now);p=r.pending
  assert p.channel=="bilateral"and r._arm_coverage_priority_used
  assert any(e["kind"]=="body_arm_coverage_priority"for e in r.events)
  payload=r.workers["left"].jobs[-1].payload;compute=planning_factory(cfg,"left")
  answer=compute({**payload,"deadline_ns":time.monotonic_ns()+40_000_000});assert answer["accepted"],answer
  if fence=="certificate":
   answer=dict(answer,plans=tuple(replace(z,certificate=replace(z.certificate,accepted=False))for z in answer["plans"]))
  response=SimpleNamespace(identity=p.identity,deadline_ns=p.worker_deadline_ns,started_ns=now,finished_ns=now+1_000_000,error=None,payload=answer)
  r.workers["left"].result=SimpleNamespace(identity=p.identity,materialize=lambda:response)
  if fence=="stop":rig.s.stop("test","operator",rig.s.session_epoch,now)
  if fence=="release":rig.s.grip("right",False,"operator",rig.s.session_epoch,now)
  if fence=="fault":rig.s.set_health(healthy=False,now_ns=now)
  if fence=="clock":rig.s.set_health(clock_valid=False,now_ns=now)
  if fence=="source80":
   old=rig.s.channels["right"].latest
   fresh=replace(old,sequence=old.sequence+1,source=SourceTime("xr",now,now,now+1_000_000_000,now))
   assert rig.s.submit_intent(fresh,now)
  r.step(now+1000)
  assert r.stats["arm_commits"]==({"left":1,"right":1}if fence is None else{"left":0,"right":0})
  if fence=="stop":assert rig.s.stop_latched
  if fence=="release":assert not rig.s.channels["right"].grabbed
 finally:rig.close()
