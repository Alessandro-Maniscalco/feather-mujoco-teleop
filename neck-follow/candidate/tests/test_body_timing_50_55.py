"""Explicit body50/55 policy; unchanged55 maximum,45 target and legacy45/55."""
import json
from pathlib import Path
import pytest
from teleop_v2.model import PROJECT,SimulationProfile
from teleop_v2.timing_policy import timing_limits,body_owner_budgets,BODY_REVISION_50_55,BODY_REVISION_45_55
from teleop_v2.owner_pacing import OwnerPacer
PROFILE=PROJECT/'profiles/normal-teleop-owner40-work50-ceiling55-ordered-stream-v1-prospective.json'

def test_explicit_positive50_preserves_all_maxima_and_legacy45():
 raw=SimulationProfile.load(PROFILE).raw
 assert timing_limits(raw)==dict(period_ns=40000000,work_ns=55000000,p99_ns=50000000,start_gap_ns=55000000,separate_ceiling=True)
 assert body_owner_budgets(raw)==(55000000,55000000)
 legacy={**raw,'owner_work_p99_s':.045,'owner_work_revision_sha256':BODY_REVISION_45_55}
 assert timing_limits(legacy)=={**timing_limits(raw),'p99_ns':45000000}
 assert body_owner_budgets(legacy)==body_owner_budgets(raw)

@pytest.mark.parametrize('key,value',[('owner_work_p99_s',.045),('owner_work_budget_s',.065),('owner_start_gap_s',.065),('owner_work_p99_s',True),('owner_work_revision_sha256','0'*64)])
def test_unapproved_or_partial_positive50_rejected(key,value):
 raw=SimulationProfile.load(PROFILE).raw;raw[key]=value
 with pytest.raises(ValueError):timing_limits(raw)

@pytest.mark.parametrize('elapsed,exceeded',[(55000000,False),(55000001,True)])
def test_work_ceiling_stays55(elapsed,exceeded):
 p=OwnerPacer(40000000,55000000,burst_cpu_ns=5000000,motor_off_budget_ns=100000000,timing_revision_sha256=BODY_REVISION_50_55)
 assert p.complete(0,elapsed,1)['capacity_exceeded'] is exceeded

def test_500_pacing_cycles_same_as_selected45_policy():
 def pacer(rev):return OwnerPacer(40000000,55000000,burst_cpu_ns=5000000,motor_off_budget_ns=100000000,timing_revision_sha256=rev)
 a,b=pacer(BODY_REVISION_45_55),pacer(BODY_REVISION_50_55);now=0
 for i in range(500):
  cpu=(18000001,36000003,48000007,49000011)[i%4];x=a.complete(now,now+cpu+100000,cpu);assert x==b.complete(now,now+cpu+100000,cpu);now=x['next_start_ns']

# Root-owned qualification: these tests construct/step an owner and are deferred
# by the isolated helper task. Run after root integration before fresh G1.
from dataclasses import replace
import hashlib
from test_body_timing_45_55 import cfg
from teleop_v2.body_runtime import BodyRuntime

def selected(cfg):return replace(cfg,files=((str(PROFILE),hashlib.sha256(PROFILE.read_bytes()).hexdigest()),*cfg.files[1:]))

@pytest.mark.parametrize('gap,miss',[(55000000,False),(55000001,True)])
def test_actual_new50_body_start_guard(cfg,gap,miss):
 with BodyRuntime(selected(cfg),workers=False)as r:
  now=r.last_observation.sample_ns+1000000;r._last_owner_start=now-gap;r.last_cycle_motor_off_passive=False;r.step(now)
  assert ('body_owner_start_gap'in r._guard_latched)is miss
  assert r.physics_steps==20 and r.stats['substeps']==20

@pytest.mark.parametrize('delay,miss',[(54900000,False),(55100000,True)])
def test_actual_new50_body_work_guard(cfg,monkeypatch,delay,miss):
 import teleop_v2.body_runtime as module
 with BodyRuntime(selected(cfg),workers=False)as r:
  assert r.plant.enable_support();start=r.last_observation.sample_ns+1000000;clock=[start+delay]
  def now():clock[0]+=100;return clock[0]
  monkeypatch.setattr(module.time,'monotonic_ns',now);r.step(owner_started_ns=start)
  assert ('body_owner_overrun'in r._guard_latched)is miss;assert r.stats['substeps']==20

@pytest.mark.parametrize('revision',[[],{}])
def test_unhashable_revision_preserves_ValueError_rejection(revision):
 raw=SimulationProfile.load(PROFILE).raw;raw['owner_work_revision_sha256']=revision
 with pytest.raises(ValueError):timing_limits(raw)
 with pytest.raises(ValueError):OwnerPacer(40000000,55000000,burst_cpu_ns=5000000,motor_off_budget_ns=100000000,timing_revision_sha256=revision)
