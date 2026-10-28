"""Combined proof includes arm and auxiliary motion, with bounded fallback."""
from dataclasses import replace
from types import SimpleNamespace
import json,pickle,time,hashlib
import pytest
from teleop_v2.body_planning import planning_factory
from teleop_v2.body_batch import GroupTarget
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.model import PROJECT
from test_body_runtime import configuration,inputs
from test_body_planning_choices import load_configuration

@pytest.mark.parametrize('side',['left','right'])
def test_real_saved_arm_job_includes_head_in_one_complete_proof(side):
 root=PROJECT/'qualification/fixtures';index=json.loads((root/'body-planning-jobs-v1.json').read_text())
 cp=root/index['configuration'];raw=json.loads(cp.read_text());cfg=replace(load_configuration(cp,raw['files'][0][0]),arm_control_policy='ik_position_v1',scheduling_policy='arm_body_batch_v1')
 entry=index['jobs'][side];data=(root/entry['file']).read_bytes();assert hashlib.sha256(data).hexdigest()==entry['sha256']
 job=pickle.loads(data);payload=dict(job.payload);payload['targets']={'head':GroupTarget('position',tuple(float(x)for x in payload['references']['head'].state.position),payload['ordinary_s'])}
 compute=planning_factory(cfg,side)
 payload['deadline_ns']=time.monotonic_ns()+500_000_000
 result=compute(payload);assert result['accepted'],result
 assert {p.group for p in result['plans']}=={side,'head'}
 assert result['plans'][0].certificate is result['plans'][1].certificate
 assert result['plans'][0].complete_body is result['plans'][1].complete_body
 assert len(result['plans'][0].complete_body.axes)==20
 legacy=planning_factory(replace(cfg,scheduling_policy='serialized_fair_v1'),side)
 payload['deadline_ns']=time.monotonic_ns()+500_000_000
 assert legacy(payload)['reason']=='arm_job_identity'

def test_scheduler_preserves_independent_deadlines_and_body_fallback(configuration):
 cfg=replace(configuration,scheduling_policy='arm_body_batch_v1')
 with BodyRuntime(cfg,workers=False)as r:
  now=r.last_observation.sample_ns;offers={};jobs=[]
  for side in ('left','right'):
   intent=SimpleNamespace(stamp=side,sequence=1)
   offers[side]=dict(targets={},deadlines={side:now+200_000_000},sources={side:SimpleNamespace(original=1)},frames={side:'arm-frame'},intent=intent)
  offers['body']=dict(targets={'head':GroupTarget('position',(0.,1.),.1)},deadlines={'head':now+150_000_000},sources={'head':SimpleNamespace(original=2)},frames={'head':'head-frame'},intent=None)
  r._offers=lambda _: {k:{**v,**{n:dict(v[n])for n in('targets','deadlines','sources','frames')}}for k,v in offers.items()}
  r.supervisor.register_submitted_candidate=lambda *a:None
  class Worker:
   process=SimpleNamespace(exitcode=None);ready=SimpleNamespace(is_set=lambda:True)
   def submit(self,job):jobs.append(job);return True
   def close(self):pass
  r.workers={n:Worker()for n in('left','right','body')}
  r._schedule(now);p=r.pending
  assert p.channel=='left'and set(p.deadlines)=={'left','head'}
  assert p.deadlines['head']==now+150_000_000 and p.deadlines['left']==now+200_000_000
  assert p.frames=={'left':'arm-frame','head':'head-frame'}
  assert r._body_fallback and set(jobs[-1].payload['targets'])=={'head'}
  r._retire('worker_refused');r._schedule(now)
  assert r.pending.channel=='body'and not r._body_fallback
  assert r.pending.deadlines=={'head':now+150_000_000}

@pytest.mark.parametrize('policy,expected',[('serialized_fair_v1',[0]),('end_cycle_serialized_v1',[0,15]),('end_cycle_arm_body_batch_v1',[0,15])])
def test_end_cycle_checks_exact_forecast_state_after_all_fifteen_physics_steps(configuration,policy,expected):
 with BodyRuntime(replace(configuration,scheduling_policy=policy),workers=False)as r:
  calls=[];now=r.last_observation.sample_ns+1_000_000
  r._enforce=lambda _:None
  r._poll=lambda _:calls.append(r.body._step_index)
  def schedule(when):
   r.pending=SimpleNamespace(channel='left',snapshot=r.body.snapshot(when,.03),token=None,identity='explicit-test')
  r._schedule=schedule
  r.step(now)
  assert calls==expected and r.stats['substeps']==15 and r.body._step_index==15


def test_body_focus_loss_label_is_scoped_hold_and_stop_remains_dominant(configuration):
 from test_body_runtime import OwnerRig
 r=OwnerRig(replace(configuration,enable_proof_policy='stationary_16ms_20ms_v1'))
 try:
  r.enable();r.s.set_health(r.now,focused=False)
  assert r.runtime.status_label=='Holding'and r.runtime.plant.support_enabled
  assert not r.runtime._guard_latched
  r.s.stop('test-stop','operator',r.s.session_epoch,r.now)
  assert r.runtime.status_label in('Stopping','Stopped')
 finally:r.close()


def test_delivered_controls_are_read_after_physics_and_before_end_cycle_authority(configuration,monkeypatch):
 import teleop_v2.body_runtime as module
 with BodyRuntime(replace(configuration,scheduling_policy='end_cycle_bilateral_v1',arm_control_policy='ik_position_v1'),workers=False)as r:
  instant=r.last_observation.sample_ns+1_000_000;events=[]
  def clock():
   nonlocal instant
   instant+=10_000;return instant
  monkeypatch.setattr(module.time,'monotonic_ns',clock)
  monkeypatch.setattr(module.time,'sleep',lambda _:None)
  r._enforce=lambda now:events.append(('enforce',r.body._step_index,now))
  r._poll=lambda now:events.append(('admission',r.body._step_index,now))
  def schedule(when):r.pending=SimpleNamespace(channel='left',snapshot=r.body.snapshot(when,.03),token=None,identity='test')
  r._schedule=schedule
  r.step(control_ingress=lambda now:events.append(('control',r.body._step_index,now)))
  assert [row[:2]for row in events[-3:]]==[('control',15),('enforce',15),('admission',15)]
  assert events[-3][2]<events[-2][2]
