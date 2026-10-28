"""Prospective body-only timing revision; no extension of source/reference authority."""
from dataclasses import replace
from pathlib import Path
import hashlib,json
import numpy as np
import pytest
from teleop_v2.timing_policy import timing_limits,body_owner_budgets,BODY_REVISION_45_55,REVISION_40
from teleop_v2.owner_pacing import OwnerPacer
from teleop_v2.model import SimulationProfile
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.runtime import SimulationRuntime
from runtime_oracles import owner_timing_oracle,received_stop_oracle
from test_optional_head_batch import cfg
ROOT=Path(__file__).resolve().parents[1]
PARENT=ROOT/"profiles/normal-teleop-owner40-overlapping-state-handoff-v1-prospective.json"
PROFILE=PARENT.with_name("normal-teleop-owner40-work45-ceiling55-v1-prospective.json")
REV="9ed20b9b2be71c5070da5bf1a72e686ff4632b03fd24c9e14ca98e3339e0c0dc"
def raw():return json.loads(PROFILE.read_text())
def selected(c):return replace(c,files=((str(PROFILE),hashlib.sha256(PROFILE.read_bytes()).hexdigest()),*c.files[1:]))
def pacer():return OwnerPacer(40_000_000,55_000_000,burst_cpu_ns=5_000_000,motor_off_budget_ns=100_000_000,timing_revision_sha256=REV)
def test_profile_is_exact_frozen_parent_plus_four_selected_fields():
 assert hashlib.sha256(PARENT.read_bytes()).hexdigest()=="cfe725c0794fe828489abe1a88b5549610610eb5a7ccf531a864ddbb39ff6d99"
 a=json.loads(PARENT.read_text());b=raw();assert set(a)==set(b)
 assert {k:v for k,v in b.items()if a[k]!=v}==dict(owner_work_p99_s=.045,owner_work_budget_s=.055,owner_start_gap_s=.055,owner_work_revision_sha256=REV)
 assert BODY_REVISION_45_55==REV
 assert SimulationProfile.load(PROFILE).raw==b
 assert timing_limits(b)==dict(period_ns=40_000_000,work_ns=55_000_000,p99_ns=45_000_000,start_gap_ns=55_000_000,separate_ceiling=True)
@pytest.mark.parametrize("key,value",[("owner_work_p99_s",.04),("owner_work_p99_s",True),("owner_work_p99_s","0.045"),("owner_work_budget_s",.05),("owner_work_budget_s",float("nan")),("owner_start_gap_s",.055000001),("owner_work_revision_sha256","0"*64),("executor_period_s",.045),("physics_period_s",.001)])
def test_partial_mistyped_or_inconsistent_revision_refuses(tmp_path,key,value):
 a=raw();a[key]=value;p=tmp_path/"bad.json";p.write_text(json.dumps(a))
 with pytest.raises(ValueError):SimulationProfile.load(p)
@pytest.mark.parametrize("key",["owner_work_p99_s","owner_work_budget_s","owner_start_gap_s","owner_work_revision_sha256"])
def test_missing_revision_member_refuses(key):
 a=raw();a.pop(key)
 with pytest.raises(ValueError):timing_limits(a)
def test_legacy_body_and_generic_defaults_remain_exact():
 old=json.loads(PARENT.read_text());assert timing_limits(old)==dict(period_ns=40_000_000,work_ns=50_000_000,p99_ns=40_000_000,start_gap_ns=50_000_000,separate_ceiling=True)
 for a in ({"executor_period_s":.03},{"executor_period_s":.04},old):assert body_owner_budgets(a)==(50_000_000,50_000_000)
 assert timing_limits({"executor_period_s":.03})==dict(period_ns=30_000_000,work_ns=30_000_000,p99_ns=30_000_000,start_gap_ns=60_000_000,separate_ceiling=False)
 assert body_owner_budgets(raw())==(55_000_000,55_000_000)
def test_legacy_arm_owner_rejects_body_only_revision_before_model_construction():
 with pytest.raises(ValueError,match="complete_body_only_timing"):SimulationRuntime(profile_path=PROFILE,workers=False)
@pytest.mark.parametrize("args,kwargs",[((40_000_000,55_000_000),{}),((40_000_000,55_000_000),dict(burst_cpu_ns=5_000_000)),((40_000_000,55_000_000),dict(burst_cpu_ns=5_000_000,timing_revision_sha256="0"*64)),((40_000_000,50_000_000),dict(burst_cpu_ns=5_000_000,timing_revision_sha256=REV)),((30_000_000,55_000_000),dict(burst_cpu_ns=5_000_000,timing_revision_sha256=REV)),((40_000_000,55_000_000),dict(burst_cpu_ns=True,timing_revision_sha256=REV))])
def test_pacer_needs_exact_selected_revision_and_unchanged_cpu_policy(args,kwargs):
 with pytest.raises(ValueError):OwnerPacer(*args,**kwargs)
@pytest.mark.parametrize("delay,passed",[(54_999_999,True),(55_000_000,True),(55_000_001,False)])
def test_exact_enabled_capacity_boundary_never_hides_work_or_cpu(delay,passed):
 v=pacer().complete(0,delay,1);assert (not v["capacity_exceeded"])is passed
 assert v["work_ns"]==delay and v["thread_cpu_ns"]==1
@pytest.mark.parametrize("delay,passed",[(99_999_999,True),(100_000_000,True),(100_000_001,False)])
def test_exact_motor_off_ceiling_remains100ms(delay,passed):
 v=pacer().complete(0,delay,1,motor_off_passive=True);assert(not v["capacity_exceeded"])is passed
 assert v["capacity_budget_ns"]==100_000_000
def test_integer_cpu_bucket_and_schedule_are_identical_except_capacity_verdict():
 old=OwnerPacer(40_000_000,50_000_000,burst_cpu_ns=5_000_000,motor_off_budget_ns=100_000_000);new=pacer();now=used=0;old_fail=new_fail=False
 for i in range(500):
  cpu=(18_000_001,36_000_003,48_000_007,49_000_011)[i%4];wall=cpu+100_000
  a=old.complete(now,now+wall,cpu);b=new.complete(now,now+wall,cpu)
  assert {k:v for k,v in a.items()if k not in("capacity_exceeded","capacity_budget_ns")}=={k:v for k,v in b.items()if k not in("capacity_exceeded","capacity_budget_ns")}
  used+=cpu;old_fail|=a["capacity_exceeded"];new_fail|=b["capacity_exceeded"];assert b["next_start_ns"]>=max(now+40_000_000,now+wall);now=b["next_start_ns"];assert used*1_000_000<=now*900_000+5_000_000*1_000_000
 assert old_fail and not new_fail
def test_sustained_cpu_that_needs_over55ms_still_fails():
 p=pacer();now=0;rows=[]
 for _ in range(20):
  r=p.complete(now,now+51_000_000,51_000_000);rows.append(r);now=r["next_start_ns"]
 assert any(r["capacity_exceeded"]for r in rows)
@pytest.mark.parametrize("delay,passed",[(54_999_999,True),(55_000_000,True),(55_000_001,False)])
def test_native_received_stop_to_completed_dispatch_is_still_original_and_bounded(delay,passed):
 row=dict(action="priority-stop-dispatch",accepted=True,source_ns=1,native_received_ns=100,dispatch_started_ns=100+delay-1,dispatch_finished_ns=100+delay,latched_before=False,latched_after=True)
 checks,evidence=received_stop_oracle([row],raw());assert checks["received_stop_recognition_within_owner_budget"]is passed;assert evidence["budget_ns"]==55_000_000
 assert not received_stop_oracle([row],json.loads(PARENT.read_text()))[0]["received_stop_recognition_within_owner_budget"]
 row["latched_after"]=False;assert not received_stop_oracle([row],raw())[0]["received_stop_recognition_within_owner_budget"]
def test_p99_and_start_gap_limits_do_not_change_nominal40ms_or_hide_tails():
 rows=[dict(owner_cycle_wall_ns=45_000_000,owner_cycle_started_ns=i*55_000_000)for i in range(100)]
 checks,e=owner_timing_oracle(rows,raw());assert all(checks.values())and e["target_period_miss_count"]==100
 rows[-1]["owner_cycle_wall_ns"]+=1;assert not owner_timing_oracle(rows,raw())[0]["nominal_owner_target_p99"]
 rows[-1]["owner_cycle_wall_ns"]-=1;rows[-1]["owner_cycle_started_ns"]+=1;assert not owner_timing_oracle(rows,raw())[0]["nominal_owner_start_gap_ceiling"]
 assert not owner_timing_oracle(rows[:99],raw())[0]["nominal_owner_timing_evidence_complete"]
@pytest.mark.parametrize("use_new,gap,miss",[(True,55_000_000,False),(True,55_000_001,True),(False,50_000_000,False),(False,50_000_001,True)])
def test_actual_body_owner_start_guard_uses_only_selected_revision(cfg,use_new,gap,miss):
 c=selected(cfg)if use_new else replace(cfg,files=((str(PARENT),hashlib.sha256(PARENT.read_bytes()).hexdigest()),*cfg.files[1:]))
 with BodyRuntime(c,workers=False)as r:
  now=r.last_observation.sample_ns+1_000_000;r._last_owner_start=now-gap;r.last_cycle_motor_off_passive=False;r.step(now)
  assert ("body_owner_start_gap"in r._guard_latched)is miss
  assert r.physics_steps==20 and r.stats["substeps"]==20
@pytest.mark.parametrize("use_new,delay,miss",[(True,54_900_000,False),(True,55_100_000,True),(False,50_100_000,True)])
def test_actual_body_work_guard_retains_per_quantum_and_complete_cycle_checks(cfg,monkeypatch,use_new,delay,miss):
 import teleop_v2.body_runtime as module
 c=selected(cfg)if use_new else replace(cfg,files=((str(PARENT),hashlib.sha256(PARENT.read_bytes()).hexdigest()),*cfg.files[1:]))
 with BodyRuntime(c,workers=False)as r:
  assert r.plant.enable_support();start=r.last_observation.sample_ns+1_000_000;clock=[start+delay]
  def now():clock[0]+=100;return clock[0]
  monkeypatch.setattr(module.time,"monotonic_ns",now);r.step(owner_started_ns=start)
  assert ("body_owner_overrun"in r._guard_latched)is miss;assert r.stats["substeps"]==20
def test_exact_original_reference_expiry_brakes_even_when_owner_has55ms(cfg):
 from teleop_v2.motion import JointState,ReferenceExecutor,MotionGenerator
 from teleop_v2.body_groups import GroupProfile
 _,body,_,_=selected(cfg).load();p=GroupProfile(body,"head");r=ReferenceExecutor(np.zeros(2),p);path=MotionGenerator(p).propose(r.state,np.array([.1,.1])).export();start=1_000_000_000
 r.commit(path,start+4_000_000,pursuit_budget_ns=100_000_000);r.advance(.002,start+2_000_000);r.advance(.002,start+4_000_000)
 assert r.mode=="braking"and r.deadline_ns==start+4_000_000

@pytest.mark.parametrize("use_new,gap",[(False,50_000_000),(True,55_000_000)])
def test_exact_app_pacer_setup_passes_revision_only_for_selected_body_profile(use_new,gap):
 import ast
 from types import SimpleNamespace
 from teleop_v2.owner_pacing import validate
 app=next(p/"operator-app/session.py"for p in(ROOT.parent,ROOT.parent.parent)if(p/"operator-app/session.py").is_file())
 # Execute the real isolated startup branch; no session, process or owner runs.
 tree=ast.parse(app.read_text());branch=next(n for n in ast.walk(tree)if isinstance(n,ast.If)and isinstance(n.test,ast.Call)and isinstance(n.test.func,ast.Name)and n.test.func.id=="paced_profile")
 scope=dict(selected_profile=SimpleNamespace(raw=raw()if use_new else json.loads(PARENT.read_text())),paced_profile=validate,OwnerPacer=OwnerPacer,recorder=SimpleNamespace(stream=lambda *a:1))
 exec(compile(ast.Module(body=[branch],type_ignores=[]),str(app),"exec"),scope)
 p=scope["pacer"];assert p.start_gap_ns==gap and p.period_ns==40_000_000 and p.cpu_limit_ppm==900_000 and p.burst_cpu_ns==5_000_000 and p.motor_off_budget_ns==100_000_000
 assert scope["pacing_revision"]==({"timing_revision_sha256":REV}if use_new else{})
