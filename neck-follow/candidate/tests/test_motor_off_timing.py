"""A slow motor-off cycle cannot obtain an active/braking timing exception."""
from types import SimpleNamespace
import pytest
from teleop_v2.owner_pacing import OwnerPacer
from teleop_v2.timing_policy import motor_off_budget
from teleop_v2.body_runtime import BodyRuntime
from test_body_runtime import configuration, inputs


def test_exact415_cpu_accounting_retains_reserve_but_needs_original_motor_off_scope():
    args=(1963381270153959,1963381345362488,74583429)
    active=OwnerPacer(40_000_000,50_000_000,burst_cpu_ns=5_000_000,motor_off_budget_ns=100_000_000)
    passive=OwnerPacer(40_000_000,50_000_000,burst_cpu_ns=5_000_000,motor_off_budget_ns=100_000_000)
    a=active.complete(*args);p=passive.complete(*args,motor_off_passive=True)
    assert a['capacity_exceeded'] and not p['capacity_exceeded']
    for k in ('next_start_ns','thread_cpu_ns','cpu_credit_after_work_units','reserve_wait_ns'):
        assert a[k]==p[k]
    assert a['capacity_budget_ns']==50_000_000 and p['capacity_budget_ns']==100_000_000
    assert passive.complete(p['next_start_ns'],p['next_start_ns']+100_000_001,1,motor_off_passive=True)['capacity_exceeded']


@pytest.mark.parametrize('value',[None,False,{},'other',True])
def test_partial_or_unknown_motor_off_profile_cannot_select_budget(value):
    with pytest.raises(ValueError,match='explicit_motor_off_passive_timing'):
        motor_off_budget(dict(motor_off_timing_policy=value,motor_off_work_budget_s=.1,executor_period_s=.04,owner_cpu_burst_ns=5_000_000))


def test_old_pacer_never_accepts_unselected_passive_claim():
    with pytest.raises(ValueError,match='declared_motor_off_passive_cycle'):
        OwnerPacer(40_000_000,50_000_000,burst_cpu_ns=5_000_000).complete(0,60_000_000,1,motor_off_passive=True)


@pytest.mark.parametrize('break_scope',[None,'support','enabled','operation','reference','force','unselected'])
def test_all_motor_off_conditions_bind_actual_owner_work(configuration,monkeypatch,break_scope):
    import teleop_v2.body_runtime as module
    with BodyRuntime(configuration,workers=False)as r:
        r.profile=SimpleNamespace(raw=dict(r.profile.raw,motor_off_timing_policy='motor_off_passive_100ms_v1'))
        assert r._motor_off_passive()
        if break_scope=='support':r.plant.support_enabled=True
        elif break_scope=='enabled':r.supervisor.operator_enabled=True
        elif break_scope=='operation':r.operations.phase='supported_hold'
        elif break_scope=='reference':r.wheels.reference.mode='braking'
        elif break_scope=='force':r.last_observation.actuator_force[0]=.001
        elif break_scope=='unselected':r.profile.raw.pop('motor_off_timing_policy')
        assert r._motor_off_passive()is(break_scope is None)
        if break_scope is not None:return
        start=r.last_observation.sample_ns+1_000_000;clock=[start+75_000_000]
        def now():clock[0]+=1000;return clock[0]
        monkeypatch.setattr(module.time,'monotonic_ns',now)
        r.step(owner_started_ns=start)
        assert r.last_cycle_motor_off_passive
        assert 'body_owner_overrun'not in r._guard_latched
        assert r.stats['substeps']==r.physics_steps
        r.profile.raw.pop('motor_off_timing_policy')
        r.step(owner_started_ns=clock[0])
        assert not r.last_cycle_motor_off_passive
