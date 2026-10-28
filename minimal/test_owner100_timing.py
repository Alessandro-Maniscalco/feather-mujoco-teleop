"""Prospective owner100 declaration and independent reader boundaries; no live owner."""
import copy
import os
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from teleop_v2.model import SimulationProfile
from teleop_v2.timing_policy import timing_limits, body_owner_budgets, BODY_REVISION_50_100, BODY_REVISION_50_65
from teleop_v2.owner_pacing import OwnerPacer
from runtime_oracles import received_stop_oracle
import timing_record
import rhoda_readback
import read_endurance
import read_g4_campaign as g4
from pacing import CyclePacer

CANDIDATE=Path(os.environ.get('TELEOP_MINIMAL_TEST_CANDIDATE',str(Path(__file__).resolve().parents[1]/'neck-follow/candidate')))
PROFILE=CANDIDATE/'profiles/normal-teleop-owner40-work50-ceiling65-head-coverage-v1-prospective.json'

def profile(selected=True):
    raw=json.loads(PROFILE.read_text())
    if selected:
        raw.update(owner_work_budget_s=.1,owner_start_gap_s=.1,owner_work_revision_sha256=BODY_REVISION_50_100)
    return raw

def pacer(raw):
    return CyclePacer(SimpleNamespace(raw=raw)).pacer

def fixture(raw,work=100_000_000,gap=100_000_000,ordinary_work=40_000_000):
    p=pacer(raw);rows=[];samples=[];previous=None
    for i in range(100):
        start=1_000_000_000+i*gap;wall=work if i==99 else ordinary_work;end=start+wall
        pacing=p.complete(start,end,1_000_000)
        tail=dict(observed_ns=end,thread_cpu_ns=(i+1)*1_000_000,publication_tail_cpu_ns=0,
            cpu_credit_units=p.credit_units,next_start_ns=pacing['next_start_ns'],
            capacity_exceeded=pacing['capacity_exceeded'])
        row=dict(loop_started_ns=start,loop_completed_ns=end,loop_work_ns=wall,
            loop_thread_cpu_ns=1_000_000,loop_measured_thread_cpu_ns=1_000_000,
            thread_cpu_at_start_ns=i*1_000_000,thread_cpu_at_complete_ns=(i+1)*1_000_000,
            carried_tail_cpu_ns=0,loop_start_gap_ns=None if i==0 else gap,pacing=pacing,
            previous_wait=previous,first_revision=20*i,final_revision=20*i+20,
            final_sample_ns=start+20_000,simulation_s=(i+1)*.04)
        rows.append(row);previous=tail
        for j in range(1,21):
            samples.append(dict(physics_revision=i*20+j,original_ns=start+j*1000,
                simulation_time_ns=(i*20+j)*2_000_000,
                flags=dict(acquired_support_enabled=True,owner_support_enabled=True,operator_enabled=True,stop_latched=False),
                actuator_force=np.zeros(23),qvel=np.zeros(29),qacc=np.zeros(29),authority=[]))
    return samples,rows,dict(cycles=100,shutdown_cycles=[],final_pacing_tail=previous)

def normal_checks(samples,rows,close,raw):
    return rhoda_readback.timing_checks(samples,rows,close,raw)[0]

def g4_audit(rows,close,raw):
    calls=[];parent=SimpleNamespace(online=None,timing_limits=timing_limits(raw),add_cycle_timing=lambda *a:calls.append(a))
    audit=g4.TimingAudit(parent)
    for row in rows:audit.push(row,None,True,False,True)
    result=audit.finish(close['final_pacing_tail'],close)
    assert len(calls)==100
    return result

def test_exact_selected_revision_and_legacy_profile_are_separate():
    new=profile();old=SimulationProfile.load(PROFILE).raw
    assert old['owner_work_revision_sha256']==BODY_REVISION_50_65
    assert {k:v for k,v in new.items() if old[k]!=v}==dict(
        owner_work_budget_s=.1,owner_start_gap_s=.1,owner_work_revision_sha256=BODY_REVISION_50_100)
    assert timing_limits(new)==dict(period_ns=40_000_000,work_ns=100_000_000,p99_ns=50_000_000,start_gap_ns=100_000_000,separate_ceiling=True)
    assert body_owner_budgets(new)==(100_000_000,100_000_000)
    assert body_owner_budgets(old)==(65_000_000,65_000_000)
    assert body_owner_budgets(dict(executor_period_s=.04))==(50_000_000,50_000_000)

@pytest.mark.parametrize('key,value',[
    ('owner_work_budget_s',True),('owner_work_budget_s',float('nan')),('owner_work_budget_s',.100000001),
    ('owner_work_budget_s',.065),('owner_work_budget_s','0.1'),
    ('owner_start_gap_s',.100000001),('owner_start_gap_s',.065),('owner_start_gap_s',100),
    ('owner_work_p99_s',.1),('owner_work_p99_s',True),('owner_work_p99_s',float('inf')),
    ('owner_work_revision_sha256','0'*64),('owner_work_revision_sha256',BODY_REVISION_50_65),
    ('owner_work_revision_sha256',[]),('executor_period_s',.1),('physics_period_s',.001)])
def test_malformed_or_unselected_declaration_fails(key,value):
    raw=profile();raw[key]=value
    with pytest.raises(ValueError):timing_limits(raw)

@pytest.mark.parametrize('key',['owner_work_budget_s','owner_work_p99_s','owner_start_gap_s','owner_work_revision_sha256'])
def test_partial_declaration_fails(key):
    raw=profile();raw.pop(key)
    with pytest.raises(ValueError):timing_limits(raw)

@pytest.mark.parametrize('elapsed,exceeded',[(99_999_999,False),(100_000_000,False),(100_000_001,True)])
def test_selected_capacity_boundary_and_legacy65(elapsed,exceeded):
    new=pacer(profile()).complete(0,elapsed,1)
    assert new['capacity_exceeded'] is exceeded
    assert new['capacity_budget_ns']==100_000_000
    assert pacer(profile(False)).complete(0,elapsed,1)['capacity_exceeded'] is True

@pytest.mark.parametrize('gap,revision,burst',[
    (100_000_000,None,5_000_000),(100_000_000,BODY_REVISION_50_65,5_000_000),
    (65_000_000,BODY_REVISION_50_100,5_000_000),(100_000_001,BODY_REVISION_50_100,5_000_000),
    (100_000_000,BODY_REVISION_50_100,0),(100_000_000,BODY_REVISION_50_100,True)])
def test_pacer_requires_exact_selection(gap,revision,burst):
    with pytest.raises(ValueError):OwnerPacer(40_000_000,gap,burst_cpu_ns=burst,timing_revision_sha256=revision)

def test_selection_never_changes_cpu_schedule_or_finite_credit():
    old,new=pacer(profile(False)),pacer(profile());now=used=0
    for i in range(500):
        cpu=(18_000_001,36_000_003,48_000_007,98_000_011)[i%4]
        a=old.complete(now,now+cpu+100_000,cpu);b=new.complete(now,now+cpu+100_000,cpu)
        assert {k:v for k,v in a.items() if k not in ('capacity_exceeded','capacity_budget_ns')}=={
            k:v for k,v in b.items() if k not in ('capacity_exceeded','capacity_budget_ns')}
        used+=cpu;now=b['next_start_ns']
        assert used*1_000_000<=now*900_000+5_000_000*1_000_000
    assert b['cpu_burst_ns']==5_000_000

@pytest.mark.parametrize('delay,okay',[(64_999_999,True),(65_000_000,True),(65_000_001,False),(100_000_000,False)])
def test_received_stop_stays65_with_completed_latch(delay,okay):
    row=dict(action='priority-stop-dispatch',accepted=True,source_ns=0,native_received_ns=1,
        dispatch_started_ns=1,dispatch_finished_ns=1+delay,latched_before=False,latched_after=True)
    checks,detail=received_stop_oracle([row],profile())
    assert detail['budget_ns']==65_000_000 and checks['received_stop_recognition_within_owner_budget'] is okay
    row['latched_after']=False
    assert not received_stop_oracle([row],profile())[0]['received_stop_recognition_within_owner_budget']

@pytest.mark.parametrize('work,gap,work_ok,gap_ok',[
    (99_999_999,100_000_000,True,True),(100_000_000,100_000_000,True,True),
    (100_000_001,100_000_000,False,True),(100_000_000,100_000_001,True,False)])
def test_normal_and_g4_independent_boundaries(work,gap,work_ok,gap_ok):
    raw=profile();samples,rows,close=fixture(raw,work,gap)
    checks=normal_checks(samples,rows,close,raw)
    assert checks['integer_CPU90pct_5ms_no_catchup']
    assert checks['complete_cycle_final_step_binding']
    assert checks['supported_work_p99']
    assert checks['supported_work_max'] is work_ok and checks['supported_start_max'] is gap_ok
    detail=g4_audit(rows,close,raw)
    assert (detail['supported_work_max_ns']<=100_000_000) is work_ok
    assert (detail['supported_start_max_ns']<=100_000_000) is gap_ok
    window=g4.WindowState(0,0,{'left':1.,'right':1.},timing_limits(raw))
    for row in rows:window.add_timing(row['loop_work_ns'],row['loop_start_gap_ns'])
    wc=window.finalize({'left':0,'right':0})['checks']
    assert wc['supported_work_max100ms'] is work_ok and wc['supported_start_spacing100ms'] is gap_ok

def test_p99_and_legacy_defaults_remain_independent():
    raw=profile();samples,rows,close=fixture(raw,50_000_001,ordinary_work=50_000_001)
    assert not normal_checks(samples,rows,close,raw)['supported_work_p99']
    assert g4_audit(rows,close,raw)['supported_work_p99_ns']>50_000_000
    samples,rows,close=fixture(raw,65_000_001)
    assert all(normal_checks(samples,rows,close,raw).values())
    assert not normal_checks(samples,rows,close,profile(False))['supported_work_max']
    assert not normal_checks(samples,rows,close,None)['supported_work_max']
    assert read_endurance.timing_checks(rows,samples,close,raw)[0]['supported_work_p99_50ms_max100ms']
    assert not read_endurance.timing_checks(rows,samples,close)[0]['supported_work_p99_50ms_max65ms']

@pytest.mark.parametrize('damage',['cpu','carry','tail','catchup','capacity','final_binding'])
def test_corrupted_accounting_and_step_binding_still_fail(damage):
    raw=profile();samples,rows,close=fixture(raw)
    if damage=='cpu':rows[0]['thread_cpu_at_complete_ns']+=1
    elif damage=='carry':rows[1]['carried_tail_cpu_ns']+=1
    elif damage=='tail':close['final_pacing_tail']['publication_tail_cpu_ns']+=1
    elif damage=='catchup':rows[1]['loop_started_ns']=rows[0]['pacing']['next_start_ns']-1
    elif damage=='capacity':rows[-1]['pacing']['capacity_exceeded']=True
    else:samples[-1]['original_ns']+=1
    checks=normal_checks(samples,rows,close,raw)
    if damage=='final_binding':assert not checks['complete_cycle_final_step_binding']
    else:
        assert not checks['integer_CPU90pct_5ms_no_catchup']
        with pytest.raises(ValueError):g4_audit(rows,close,raw)

def test_readers_reject_malformed_selected_values():
    raw=profile();samples,rows,close=fixture(raw);raw['owner_start_gap_s']=.101
    with pytest.raises(ValueError):normal_checks(samples,rows,close,raw)
    with pytest.raises(ValueError):read_endurance.timing_checks(rows,samples,close,raw)
    with pytest.raises(ValueError):timing_record.audit_pacing(rows,close['final_pacing_tail'],raw)

def test_complete_typed_profile_load_accepts_selected_values_without_profile_write(monkeypatch):
    raw=profile();read_text=Path.read_text
    def selected(path,*args,**kwargs):
        return json.dumps(raw) if path==PROFILE else read_text(path,*args,**kwargs)
    monkeypatch.setattr(Path,'read_text',selected)
    assert SimulationProfile.load(PROFILE).raw==raw
    raw['owner_start_gap_s']=.100000001
    with pytest.raises(ValueError):SimulationProfile.load(PROFILE)

@pytest.mark.parametrize('elapsed,exceeded',[(99_999_999,False),(100_000_000,False),(100_000_001,True)])
def test_existing_legacy_motor_off_allowance_stays100(elapsed,exceeded):
    row=pacer(profile(False)).complete(0,elapsed,1,motor_off_passive=True)
    assert row['capacity_budget_ns']==100_000_000
    assert row['capacity_exceeded'] is exceeded

def test_original_low_work_passive_budget_metadata_does_not_change_legacy_accounting():
    raw=profile(False);samples,rows,close=fixture(raw,40_000_000,65_000_000)
    for row in rows:
        row['pacing'].update(motor_off_passive=True,capacity_budget_ns=100_000_000)
    for sample in samples:
        sample['flags']={k:False for k in sample['flags']}
    checks=normal_checks(samples,rows,close,raw)
    assert all(checks.values())
    parent=SimpleNamespace(online=None,timing_limits=timing_limits(raw),add_cycle_timing=lambda *a:None)
    audit=g4.TimingAudit(parent)
    for row in rows:audit.push(row,None,False,True,True)
    assert audit.finish(close['final_pacing_tail'],close)['proved_passive_cycles']==100

@pytest.mark.parametrize('wall,okay',[(50_000_000,True),(50_000_001,False)])
def test_p99_exact50_boundary_in_normal_and_g4_window(wall,okay):
    raw=profile();samples,rows,close=fixture(raw,wall,ordinary_work=wall)
    assert normal_checks(samples,rows,close,raw)['supported_work_p99'] is okay
    window=g4.WindowState(0,0,{'left':1.,'right':1.},timing_limits(raw))
    for row in rows:window.add_timing(row['loop_work_ns'],row['loop_start_gap_ns'])
    assert window.finalize({'left':0,'right':0})['checks']['supported_work_p99_50ms'] is okay

def test_g4_entry_validates_exact_profile_and_propagates_to_windows(monkeypatch):
    raw=profile()
    cfg=SimpleNamespace(load=lambda:(SimpleNamespace(raw=raw),None,None,None))
    monkeypatch.setattr(g4,'_validate_course_inputs',lambda *a:({},None,None,cfg,None,None,None,None,[{'left':1.,'right':1.}]*240))
    reader=g4.CampaignReader('/runtime','/candidate','/course','/browser','/resources')
    reader.origin_ns=0
    assert reader.timing_limits==timing_limits(raw)
    assert reader.window(0).timing_limits==reader.timing_limits
    raw['owner_work_budget_s']=.101
    with pytest.raises(ValueError):g4.CampaignReader('/runtime','/candidate','/course','/browser','/resources')
