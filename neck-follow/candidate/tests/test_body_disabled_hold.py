"""Passive proof refresh grants no actuation, input lease or fault reset."""
from dataclasses import asdict,replace
import json,sys
import numpy as np
import pytest
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.model import PROJECT
from test_body_runtime import configuration,inputs,OwnerRig

@pytest.fixture
def passive(configuration):
    r=OwnerRig(replace(configuration,disabled_hold_policy='proved_passive_hold_v1'))
    r.advance(20)
    yield r
    r.close()

def test_passive_nominal_has_full_proof_but_never_enables_or_changes_physics(passive):
    r=passive;runtime=r.runtime;runtime._disabled_hold_checked_ns=None
    q=runtime.plant.data.qpos.copy();v=runtime.plant.data.qvel.copy();time_s=runtime.plant.data.time
    history=runtime.guard.last_velocity.copy();old_epoch=runtime.body.epoch
    assert runtime._refresh_disabled_hold(r.now)
    assert np.array_equal(q,runtime.plant.data.qpos)and np.array_equal(v,runtime.plant.data.qvel)
    assert runtime.plant.data.time==time_s and np.array_equal(history,runtime.guard.last_velocity)
    assert not runtime.plant.support_enabled and not r.s.operator_enabled
    assert not np.any(runtime.plant.data.actuator_force)and not runtime.pending
    assert runtime.body.epoch!=old_epoch and runtime.stats['jobs']==runtime.stats['commits']==0
    event=runtime.events[-1]
    assert event['kind']=='body_disabled_hold_proved'and event['motion_authority']is False
    assert event['certificate'].accepted and event['certificate'].proof_kind=='scheduled'
    assert np.array_equal(event['certificate'].origin_qpos,q)
    assert not runtime._refresh_disabled_hold(r.now+1)  # Bounded one-second cadence.
    r.enable()
    assert runtime.plant.support_enabled and r.s.operator_enabled
    assert not r.s.calibrated and not any(c.grabbed for c in r.s.channels.values())

@pytest.mark.parametrize('blocker',['support','enabled','parking','unhealthy','fault','pending','moving'])
def test_refresh_cannot_erase_active_motion_or_fault(passive,blocker,monkeypatch):
    r=passive;runtime=r.runtime;runtime._disabled_hold_checked_ns=None
    if blocker=='support':runtime.plant.support_enabled=True
    elif blocker=='enabled':r.s.operator_enabled=True
    elif blocker=='parking':runtime.operations.phase='parking'
    elif blocker=='unhealthy':r.s.healthy=False
    elif blocker=='fault':runtime._guard_latched.add('original_fault')
    elif blocker=='pending':runtime.pending=object()
    else:monkeypatch.setattr(runtime,'at_rest',lambda _:False)
    old=runtime.body;certificate=runtime.certificate
    try:
        assert not runtime._refresh_disabled_hold(r.now)
        assert runtime.body is old and runtime.certificate is certificate
    finally:
        if blocker=='pending':runtime.pending=None

@pytest.mark.parametrize('failure',['rejected','foreign_origin','late','expired'])
def test_failed_new_proof_leaves_the_old_envelope_and_nominal_intact(passive,failure,monkeypatch):
    r=passive;runtime=r.runtime;runtime._disabled_hold_checked_ns=None
    original=runtime.validator.validate_scheduled
    def proof(*args,**kwargs):
        if failure=='expired':raise TimeoutError('validation_deadline')
        result=original(*args,**kwargs)
        if failure=='rejected':result=replace(result,accepted=False)
        if failure=='foreign_origin':result=replace(result,origin_qpos=np.zeros_like(result.origin_qpos))
        return result
    monkeypatch.setattr(runtime.validator,'validate_scheduled',proof)
    if failure=='late':
        values=iter((1_000_000_000,1_020_000_000))
        monkeypatch.setattr('teleop_v2.body_runtime.time.monotonic_ns',lambda:next(values))
        # No native wall-clock proof under a synthetic deadline.
        monkeypatch.setattr(runtime.validator,'validate_scheduled',lambda *a,**k:runtime.certificate)
    old=runtime.body;certificate=runtime.certificate
    assert not runtime._refresh_disabled_hold(r.now)
    assert runtime.body is old and runtime.certificate is certificate
    assert not runtime.plant.support_enabled and not r.s.operator_enabled

def test_legacy_identity_and_entry_remain_distinct(configuration,tmp_path):
    sys.path.insert(0,str(PROJECT.parents[1]/'operator-app'))
    from body_entry import load_configuration
    raw=asdict(configuration);raw.pop('disabled_hold_policy');path=tmp_path/'legacy.json';path.write_text(json.dumps(raw))
    old=load_configuration(path,configuration.files[0][0])
    assert old==configuration and old.identity==configuration.identity
    new=replace(old,disabled_hold_policy='proved_passive_hold_v1');assert new.identity!=old.identity
    for bad in(None,True,'unproved'):
        with pytest.raises(ValueError):replace(old,disabled_hold_policy=bad).load()
