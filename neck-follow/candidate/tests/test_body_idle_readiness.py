"""Readiness uses only the existing bounded post-physics idle interval."""
from dataclasses import replace
from types import SimpleNamespace
import pytest
from teleop_v2.body_runtime import BodyRuntime
from test_body_runtime import configuration,inputs

def exercise(configuration,monkeypatch,ready_ns,stalled_clock=False):
 import teleop_v2.body_runtime as module
 r=BodyRuntime(replace(configuration,scheduling_policy='end_cycle_complete_batch_v1',arm_control_policy='ik_position_v1'),workers=False)
 start=r.last_observation.sample_ns+1_000_000;clock=[start];sleeps=[];polls=[]
 def now():clock[0]+=1_000;return clock[0]
 def sleep(seconds):
  sleeps.append(seconds)
  if not stalled_clock:clock[0]+=round(seconds*1e9)
 monkeypatch.setattr(module.time,'monotonic_ns',now);monkeypatch.setattr(module.time,'sleep',sleep)
 r.profile=SimpleNamespace(raw=dict(r.profile.raw,candidate_idle_poll_policy='bounded_same_activation_v1',candidate_idle_poll_interval_ns=1_000_000,candidate_commit_offset_s=.028))
 r._enforce=lambda _:None
 def poll(when):
  polls.append((r.body._step_index,when))
  if r.pending is not None and r.body._step_index==15 and ready_ns is not None and when-start>=ready_ns:r.pending=None
 r._poll=poll
 r._schedule=lambda when:setattr(r,'pending',SimpleNamespace(channel='left',snapshot=r.body.snapshot(when,.03),identity='test',token=None))
 try:
  r.step(owner_started_ns=start)
  return dict(elapsed=clock[0]-start,sleeps=sleeps,polls=polls,pending=r.pending is not None)
 finally:r.close()

def test_result_ready_inside_old_idle_wait_is_collected_before_fixed_slot(configuration,monkeypatch):
 r=exercise(configuration,monkeypatch,25_000_000)
 assert not r['pending']and 25_000_000<=r['elapsed']<26_500_000
 assert all(step==15 for step,_ in r['polls'][1:])
 assert len(r['sleeps'])<=29 and all(0<s<=.001 for s in r['sleeps'])

def test_missing_worker_keeps_the_same_finite_idle_deadline(configuration,monkeypatch):
 r=exercise(configuration,monkeypatch,None)
 assert r['pending']and 28_000_000<=r['elapsed']<29_000_000
 assert len(r['sleeps'])<=29 and len(r['polls'])<=32

def test_faulty_idle_clock_cannot_create_an_unbounded_poll_loop(configuration,monkeypatch):
 r=exercise(configuration,monkeypatch,None,True)
 assert r['pending']and len(r['sleeps'])<=29 and len(r['polls'])<=32

@pytest.mark.parametrize('mutation',[
 {'candidate_idle_poll_policy':'other'},
 {'candidate_idle_poll_interval_ns':True},
 {'candidate_idle_poll_interval_ns':500_000},
 {'candidate_idle_poll_interval_ns':1_000_000.},
 {'candidate_commit_offset_s':.031},
 {'candidate_commit_phase':'next_cycle_v1'},
])
def test_idle_poll_profile_has_one_explicit_bounded_configuration(tmp_path,mutation):
 import json
 from teleop_v2.model import SimulationProfile,PROJECT
 raw=json.loads((PROJECT/'profiles/normal-teleop-zed-rgb640-avc-owner40-v070-head60-prospective.json').read_text())
 raw.update(candidate_idle_poll_policy='bounded_same_activation_v1',candidate_idle_poll_interval_ns=1_000_000)
 p=tmp_path/'profile.json';p.write_text(json.dumps(raw));SimulationProfile.load(p)
 raw.update(mutation);p.write_text(json.dumps(raw))
 with pytest.raises(ValueError,match='idle_poll'):SimulationProfile.load(p)
