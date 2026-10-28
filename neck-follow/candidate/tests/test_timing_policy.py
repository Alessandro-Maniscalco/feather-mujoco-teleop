"""Separate target/ceiling admission and unchanged original expiry boundaries."""
from pathlib import Path
import sys
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from teleop_v2.timing_policy import timing_limits,REVISION
from runtime_oracles import owner_timing_oracle
from test_candidate_runtime import rig,due,START


def profile():
    return {'executor_period_s':.03,'physics_period_s':.002,'owner_work_budget_s':.05,
        'owner_work_p99_s':.03,'owner_start_gap_s':.05,'owner_work_revision_sha256':REVISION}


@pytest.mark.parametrize('key,value',[('executor_period_s',.04),('physics_period_s',.001),
    ('owner_work_budget_s',.050001),('owner_work_budget_s',True),('owner_work_p99_s',.031),
    ('owner_start_gap_s',.06),('owner_work_revision_sha256','0'*64)])
def test_only_exact_declared_simulation_revision_is_admitted(key,value):
    raw=profile();raw[key]=value
    with pytest.raises(ValueError):timing_limits(raw)


@pytest.mark.parametrize('key',['owner_work_budget_s','owner_work_p99_s','owner_start_gap_s','owner_work_revision_sha256'])
def test_partial_revision_refuses(key):
    raw=profile();raw.pop(key)
    with pytest.raises(ValueError):timing_limits(raw)


def test_legacy_periods_keep_original_hard_ceiling():
    for period in (.01,.02,.03):
        limits=timing_limits({'executor_period_s':period})
        assert limits['work_ns']==round(period*1e9) and not limits['separate_ceiling']


@pytest.mark.parametrize('delay,healthy,hard_miss',[(30_000_001,True,0),(49_999_999,True,0),(50_000_000,True,0),(50_000_001,False,1)])
def test_late_target_cycle_is_reported_but_hard_overrun_brakes_before_actuation(monkeypatch,delay,healthy,hard_miss):
    import teleop_v2.runtime as module
    r,intent=rig();due(r,intent,.15);r._commit_due(START)
    r.period_ns=30_000_000;r.physics_steps=15;r.owner_budget_ns=50_000_000;r.timing_limits=timing_limits(profile())
    clock=START+delay;monkeypatch.setattr(module.time,'monotonic_ns',lambda:clock)
    original=r.plant.step;modes=[]
    def step(ref):
        modes.append(r.references['left'].mode);original(ref);return r.plant.observe(clock)
    r.plant.step=step;r.step(owner_started_ns=START)
    assert r.supervisor.healthy is healthy
    assert r.stats['period_overruns']==1 and r.stats['work_budget_overruns']==hard_miss
    assert len(modes)==15
    if not healthy:assert all(mode!='pursuit' for mode in modes)


@pytest.mark.parametrize('gap,miss',[(49_999_999,0),(50_000_000,0),(50_000_001,1)])
def test_hard_start_gap_uses_owner_start_even_when_prelude_phase_changes(monkeypatch,gap,miss):
    import teleop_v2.runtime as module
    r,_=rig();r.period_ns=30_000_000;r.owner_budget_ns=50_000_000;r.timing_limits=timing_limits(profile())
    r._last_owner_start_ns=START;r._last_step_start_ns=START+20_000_000
    now=START+gap+1_000_000;monkeypatch.setattr(module.time,'monotonic_ns',lambda:now)
    original=r.plant.step
    def step(ref):original(ref);return r.plant.observe(now)
    r.plant.step=step;r.step(owner_started_ns=START+gap)
    assert r.stats['missed_ticks']==miss


def test_original_input_expiry_stays_200ms_with_larger_work_ceiling(monkeypatch):
    import teleop_v2.runtime as module
    r,intent=rig();due(r,intent,.15);r._commit_due(START)
    r.period_ns=30_000_000;r.owner_budget_ns=50_000_000;r.timing_limits=timing_limits(profile())
    now=START+200_000_000;monkeypatch.setattr(module.time,'monotonic_ns',lambda:now)
    modes=[];original=r.plant.step
    def step(ref):modes.append(r.references['left'].mode);original(ref);return r.plant.observe(now)
    r.plant.step=step;r.step(owner_started_ns=now)
    assert all(mode!='pursuit' for mode in modes)


def test_quantile_cannot_hide_sustained_slow_work_or_missing_clock_evidence():
    rows=[{'owner_cycle_wall_ns':30_000_000,'owner_cycle_started_ns':1_000_000_000+i*30_000_000} for i in range(100)]
    rows[-1]['owner_cycle_wall_ns']=50_000_000
    checks,evidence=owner_timing_oracle(rows,profile())
    # Linear p99 includes1percent of the sole50ms tail; strict30ms fails.
    assert not checks['nominal_owner_target_p99']
    assert evidence['target_period_miss_count']==1
    for row in rows:row['owner_cycle_wall_ns']=12_000_000
    rows[-1]['owner_cycle_wall_ns']=50_000_000
    assert all(owner_timing_oracle(rows,profile())[0].values())
    rows[-1]['owner_cycle_started_ns']+=20_000_001
    assert not owner_timing_oracle(rows,profile())[0]['nominal_owner_start_gap_ceiling']
    rows[-1]['owner_cycle_started_ns']=None
    assert not owner_timing_oracle(rows,profile())[0]['nominal_owner_timing_evidence_complete']
    assert not owner_timing_oracle(rows[:99],profile())[0]['nominal_owner_timing_evidence_complete']


@pytest.mark.parametrize('delay,valid',[(49_999_999,True),(50_000_000,True),(50_000_001,False)])
def test_received_stop_budget_uses_original_native_receipt_and_completed_latch(delay,valid):
    from runtime_oracles import received_stop_oracle
    row={'action':'priority-stop-dispatch','accepted':True,'source_ns':START-10_000_000,
        'native_received_ns':START,'dispatch_started_ns':START+delay-1,'dispatch_finished_ns':START+delay,
        'latched_before':False,'latched_after':True}
    checks,evidence=received_stop_oracle([row],profile())
    assert checks['received_stop_recognition_within_owner_budget'] is valid
    assert checks['received_stop_new_latch_exercised']
    assert evidence['rows'][0]['source_ns']==START-10_000_000
    row['latched_after']=False
    assert not received_stop_oracle([row],profile())[0]['received_stop_recognition_within_owner_budget']
    assert not received_stop_oracle([],profile())[0]['received_stop_new_latch_exercised']
