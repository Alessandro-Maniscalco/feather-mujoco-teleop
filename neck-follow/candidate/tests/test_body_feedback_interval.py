"""Numerical source-age boundary with real proved references and MuJoCo steps.

Motor source timestamps are an explicit numerical fixture. Actual delivery-loss
and full-size braking are separately tested through the real browser/native app.
"""
from dataclasses import replace
from types import SimpleNamespace
import math,time
import numpy as np
import pytest
from teleop_v2.body_batch import BodyBatchPlanner,GroupTarget
from teleop_v2.domain import SourceTime
from test_body_runtime import configuration,inputs,OwnerRig

@pytest.mark.parametrize('age_ns,first_pursuit',[(248_000_000,True),(249_000_000,False),(250_000_000,False)])
def test_no_proved_pursuit_quantum_can_outlast_original_feedback(configuration,monkeypatch,age_ns,first_pursuit):
 r=OwnerRig(configuration)
 try:
  r.enable();r.advance(10);assert r.send(r.action('calibrate')).accepted
  r.refresh();r.heartbeat_inputs();now=r.now
  original=now-age_ns
  for side in('left','right'):
   current=r.s.channels[side].observation
   source=SourceTime('local-monotonic',original,original,now+1_000_000_000)
   r.s.channels[side].observation=replace(current,field_times=(source,)*3)
  assert r.s._feedback_reason('left',now)is None
  pitch=float(r.runtime.body.state.position[15])-.01
  action=SimpleNamespace(stamp=r.runtime.head.stamp(),head_orientation=(math.sin(-pitch/2),0.,0.,math.cos(pitch/2)))
  assert r.runtime.head.accept(action,r.time(epoch='xr'),r.frame,now)
  snapshot=r.runtime.body.snapshot(now,0.)
  planner=BodyBatchPlanner(r.runtime.geometry,r.runtime.body_profile)
  plans=planner.propose(dict(snapshot.contexts),{'head':GroupTarget('position',r.runtime.head.latest.target,.1)},r.runtime.last_observation.qpos,
   submitted_ns=now,delay_s=0.,deadline_ns=time.monotonic_ns()+500_000_000)
  assert plans is not None,planner.last_attempts
  assert r.runtime.body.commit_many(plans,snapshot,now,{'head':now+200_000_000})
  r.runtime.certificate=plans[0].certificate
  assert r.runtime.body.mode('head')=='pursuit'
  monkeypatch.setattr(r.s,'observe',lambda *_:False)
  samples=[]
  r.runtime.substep_sink=lambda o,b,w,rt:samples.append((o.original.sample_ns,rt.body.mode('head')))
  r.runtime.step(now)
  assert len(samples)==r.runtime.physics_steps
  assert (samples[0][1]=='pursuit')is first_pursuit
  assert all(mode!='pursuit'for stamp,mode in samples if stamp>original+250_000_000)
  assert r.s._last_now_ns<=r.runtime.last_observation.sample_ns
  assert not r.runtime._guard_latched
 finally:r.close()
