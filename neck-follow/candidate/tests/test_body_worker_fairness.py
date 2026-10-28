"""A stalled real worker role cannot consume the healthy peer's fair slot."""
import pytest
from dataclasses import replace
from types import SimpleNamespace
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.body_batch import GroupTarget
from test_body_runtime import configuration,inputs
from test_body_bilateral import Worker

def setup(configuration,body=False):
 cfg=replace(configuration,scheduling_policy='end_cycle_complete_batch_v1',arm_control_policy='ik_position_v1')
 r=BodyRuntime(cfg,workers=False);now=r.last_observation.sample_ns;offers={}
 for side in('left','right'):
  intent=SimpleNamespace(channel=side,stamp=side,sequence=1)
  offers[side]=dict(targets={},deadlines={side:now+200_000_000},sources={side:SimpleNamespace(original=1)},frames={side:'frame'},intent=intent,ordinary_s=.1)
 if body:offers['body']=dict(targets={'head':GroupTarget('position',(0.,1.),.1)},deadlines={'head':now+150_000_000},sources={'head':SimpleNamespace(original=2)},frames={'head':'frame'},intent=None)
 r._offers=lambda _:{k:{**v,**{n:dict(v[n])for n in('targets','deadlines','sources','frames')}}for k,v in offers.items()}
 r.supervisor.register_submitted_batch=lambda *a:None;r.supervisor.register_submitted_candidate=lambda *a:None
 r.workers={name:Worker()for name in('left','right','body')}
 return r,now

def test_timed_out_pair_worker_waits_for_its_exact_late_result_without_losing_healthy_peer(configuration):
 r,now=setup(configuration)
 try:
  r._schedule(now);identity=r.pending.identity;assert r.pending.channel=='bilateral'
  r._retire('activation_missed');r._cursor=0;r._bilateral_cooldown=0
  r._schedule(now)
  assert r.pending is not None and r.pending.channel=='right'
  assert len(r.workers['left'].jobs)==1
  r._retire('test_complete')
  # An unrelated result cannot restore the blocked role.
  r.workers['left'].result=SimpleNamespace(identity='unrelated')
  r._poll(now);r._cursor=0;r._bilateral_cooldown=0;r._schedule(now)
  assert r.pending.channel=='right';r._retire('test_complete')
  r.workers['left'].result=SimpleNamespace(identity=identity)
  r._poll(now);r._cursor=0;r._bilateral_cooldown=0;r._schedule(now)
  assert r.pending.channel=='bilateral'and len(r.workers['left'].jobs)==2
 finally:r.close()

@pytest.mark.parametrize('cooldown',[0,2])
def test_busy_body_fallback_still_schedules_an_available_arm(configuration,cooldown):
 r,now=setup(configuration,True)
 try:
  r._schedule(now);r._retire('worker_refused');r._schedule(now)
  assert r.pending.channel=='body'
  r._retire('activation_missed');r._body_fallback=True;r._bilateral_cooldown=cooldown
  r._schedule(now)
  assert r.pending is not None and r.pending.channel in('left','right','bilateral')
  assert len(r.workers['body'].jobs)==1
 finally:r.close()

def test_completed_refusal_preserves_round_robin_after_body_fallback(configuration):
 r,now=setup(configuration,True)
 try:
  r._schedule(now);assert r.pending.channel=='bilateral';r._retire('worker_refused')
  r._schedule(now);assert r.pending.channel=='body';r._retire('admitted')
  r._schedule(now);assert r.pending.channel=='left'
 finally:r.close()

def test_already_collected_result_cannot_leave_a_permanently_busy_worker(configuration):
 r,now=setup(configuration)
 try:
  r._schedule(now);assert r.pending.channel=='bilateral'
  r.pending.deferred_result=SimpleNamespace(identity=r.pending.identity)
  r._retire('activation_missed');r._cursor=0;r._bilateral_cooldown=0
  r._schedule(now)
  assert r.pending.channel=='bilateral'and len(r.workers['left'].jobs)==2
 finally:r.close()


def test_body_fallback_cannot_erase_the_right_arms_next_independent_slot(configuration):
 r,now=setup(configuration,True)
 try:
  r._schedule(now);assert r.pending.channel=='bilateral'
  r._retire('result_time_or_authority')
  r._schedule(now);assert r.pending.channel=='body';r._retire('admitted')
  r._schedule(now);assert r.pending.channel=='left'
  r._retire('result_time_or_authority')
  r._schedule(now);assert r.pending.channel=='body';r._retire('admitted')
  r._schedule(now)
  assert r.pending.channel=='right'
  assert len(r.workers['right'].jobs)==1
 finally:r.close()
