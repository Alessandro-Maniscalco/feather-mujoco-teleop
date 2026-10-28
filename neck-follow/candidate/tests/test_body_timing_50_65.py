"""Explicit prospective owner65 selection; original55 and all source authority remain."""
from pathlib import Path
from dataclasses import replace
from types import SimpleNamespace
import ast,hashlib,json
import pytest
from teleop_v2.model import PROJECT,SimulationProfile
from teleop_v2.timing_policy import timing_limits,body_owner_budgets,BODY_REVISION_50_55,BODY_REVISION_50_65
from teleop_v2.owner_pacing import OwnerPacer,validate
from teleop_v2.runtime import SimulationRuntime
from teleop_v2.body_runtime import BodyRuntime
from runtime_oracles import owner_timing_oracle,received_stop_oracle
from test_body_timing_45_55 import cfg
PROFILE=PROJECT/'profiles/normal-teleop-owner40-work50-ceiling65-head-coverage-v1-prospective.json'
PARENT=PROFILE.with_name(PROFILE.name.replace('ceiling65','ceiling55'))
def app_path(project):return next(p/'operator-app/session.py'for p in(project.parent,project.parent.parent)if(p/'operator-app/session.py').is_file())

def raw():return json.loads(PROFILE.read_text())
def pacer():return OwnerPacer(40000000,65000000,burst_cpu_ns=5000000,motor_off_budget_ns=100000000,timing_revision_sha256=BODY_REVISION_50_65)
def test_only_three_selected_fields_change_and_defaults_stay():
 a=json.loads(PARENT.read_text());b=SimulationProfile.load(PROFILE).raw
 assert {k:v for k,v in b.items()if a[k]!=v}==dict(owner_work_budget_s=.065,owner_start_gap_s=.065,owner_work_revision_sha256=BODY_REVISION_50_65)
 assert set(a)==set(b)and a['owner_work_p99_s']==b['owner_work_p99_s']==.05
 assert timing_limits(b)==dict(period_ns=40000000,work_ns=65000000,p99_ns=50000000,start_gap_ns=65000000,separate_ceiling=True)
 assert body_owner_budgets(b)==(65000000,65000000)and body_owner_budgets(a)==(55000000,55000000)
@pytest.mark.parametrize('key,value',[('owner_work_p99_s',.065),('owner_work_budget_s',.055),('owner_start_gap_s',.065000001),('owner_work_budget_s',True),('executor_period_s',.065),('physics_period_s',.001),('owner_work_revision_sha256',BODY_REVISION_50_55),('owner_work_revision_sha256',[])])
def test_partial_or_wrong_revision_refuses(key,value):
 a=raw();a[key]=value
 with pytest.raises(ValueError):timing_limits(a)
@pytest.mark.parametrize('key',['owner_work_budget_s','owner_work_p99_s','owner_start_gap_s','owner_work_revision_sha256'])
def test_missing_revision_member_refuses(key):
 a=raw();a.pop(key)
 with pytest.raises(ValueError):timing_limits(a)
@pytest.mark.parametrize('elapsed,exceeded',[(64999999,False),(65000000,False),(65000001,True)])
def test_exact65_boundary(elapsed,exceeded):assert pacer().complete(0,elapsed,1)['capacity_exceeded']is exceeded
@pytest.mark.parametrize('gap,revision',[(65000000,None),(55000000,BODY_REVISION_50_65),(65000000,BODY_REVISION_50_55),(65000001,BODY_REVISION_50_65)])
def test_no_implicit65_pacer(gap,revision):
 with pytest.raises(ValueError):OwnerPacer(40000000,gap,burst_cpu_ns=5000000,timing_revision_sha256=revision)
def test_same_integer_cpu_schedule_and_finite_credit():
 old=OwnerPacer(40000000,55000000,burst_cpu_ns=5000000,motor_off_budget_ns=100000000,timing_revision_sha256=BODY_REVISION_50_55);new=pacer();now=used=0
 for i in range(500):
  cpu=(18000001,36000003,48000007,58000011)[i%4];wall=cpu+100000;x=old.complete(now,now+wall,cpu);y=new.complete(now,now+wall,cpu)
  assert {k:v for k,v in x.items()if k not in('capacity_exceeded','capacity_budget_ns')}=={k:v for k,v in y.items()if k not in('capacity_exceeded','capacity_budget_ns')}
  used+=cpu;now=y['next_start_ns'];assert used*1000000<=now*900000+5000000*1000000
 assert y['cpu_burst_ns']==5000000
 def overload():
  p=pacer();t=0
  for _ in range(30):
   r=p.complete(t,t+60000000,60000000);t=r['next_start_ns']
  return r
 assert overload()['capacity_exceeded']
def test_original_tail_is_only_counterfactual_not_qualified():
 p=pacer();r=p.complete(2192592631885060,2192592690665686,51074008)
 assert r['work_ns']==58780626 and r['reserve_wait_ns']==0 and not r['capacity_exceeded']
 assert 2192592693357157-2192592631885060==61472097
@pytest.mark.parametrize('delay,passed',[(65000000,True),(65000001,False)])
def test_stop_completed_dispatch_and_latch_required(delay,passed):
 row=dict(action='priority-stop-dispatch',accepted=True,source_ns=1,native_received_ns=100,dispatch_started_ns=100+delay-1,dispatch_finished_ns=100+delay,latched_before=False,latched_after=True)
 checks,e=received_stop_oracle([row],raw());assert checks['received_stop_recognition_within_owner_budget']is passed and e['budget_ns']==65000000
 row['latched_after']=False;assert not received_stop_oracle([row],raw())[0]['received_stop_recognition_within_owner_budget']
def test_p99_remains50_and_startgap65_exact():
 rows=[dict(owner_cycle_wall_ns=50000000,owner_cycle_started_ns=i*65000000)for i in range(100)]
 assert all(owner_timing_oracle(rows,raw())[0].values())
 rows[-1]['owner_cycle_wall_ns']+=1;assert not owner_timing_oracle(rows,raw())[0]['nominal_owner_target_p99']
 rows[-1]['owner_cycle_wall_ns']-=1;rows[-1]['owner_cycle_started_ns']+=1;assert not owner_timing_oracle(rows,raw())[0]['nominal_owner_start_gap_ceiling']
def test_body_only_and_app_explicit_setup(tmp_path):
 with pytest.raises(ValueError,match='complete_body_only_timing'):SimulationRuntime(profile_path=PROFILE,workers=False)
 for layout in('private','canonical'):
  root=tmp_path/layout;project=root/('candidate'if layout=='private'else'neck-follow/candidate');project.mkdir(parents=True);app=root/'operator-app/session.py';app.parent.mkdir();app.write_text('portable');assert app_path(project)==app
 app=app_path(PROJECT);tree=ast.parse(app.read_text());branch=next(n for n in ast.walk(tree)if isinstance(n,ast.If)and isinstance(n.test,ast.Call)and isinstance(n.test.func,ast.Name)and n.test.func.id=='paced_profile')
 scope=dict(selected_profile=SimpleNamespace(raw=raw()),paced_profile=validate,OwnerPacer=OwnerPacer,recorder=SimpleNamespace(stream=lambda *a:1));exec(compile(ast.Module(body=[branch],type_ignores=[]),str(app),'exec'),scope)
 p=scope['pacer'];assert p.start_gap_ns==65000000 and p.period_ns==40000000 and p.cpu_limit_ppm==900000 and p.burst_cpu_ns==5000000 and p.motor_off_budget_ns==100000000
 assert scope['pacing_revision']==dict(timing_revision_sha256=BODY_REVISION_50_65)
@pytest.mark.parametrize('gap,miss',[(65000000,False),(65000001,True)])
def test_actual_body_start_guard(cfg,gap,miss):
 c=replace(cfg,files=((str(PROFILE),hashlib.sha256(PROFILE.read_bytes()).hexdigest()),*cfg.files[1:]))
 with BodyRuntime(c,workers=False)as r:
  now=r.last_observation.sample_ns+1000000;r._last_owner_start=now-gap;r.last_cycle_motor_off_passive=False;r.step(now)
  assert ('body_owner_start_gap'in r._guard_latched)is miss and r.physics_steps==20 and r.stats['substeps']==20
@pytest.mark.parametrize('delay,miss',[(64900000,False),(65100000,True)])
def test_actual_body_work_guard(cfg,monkeypatch,delay,miss):
 import teleop_v2.body_runtime as m
 c=replace(cfg,files=((str(PROFILE),hashlib.sha256(PROFILE.read_bytes()).hexdigest()),*cfg.files[1:]))
 with BodyRuntime(c,workers=False)as r:
  assert r.plant.enable_support();start=r.last_observation.sample_ns+1000000;clock=[start+delay]
  def now():clock[0]+=100;return clock[0]
  monkeypatch.setattr(m.time,'monotonic_ns',now);r.step(owner_started_ns=start)
  assert ('body_owner_overrun'in r._guard_latched)is miss and r.stats['substeps']==20
