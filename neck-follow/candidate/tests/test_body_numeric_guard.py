"""Native numerical comparisons against the complete Python guard oracle.

Native construction requires a separate explicit build; tests never compile or
fall back. Injected states are numerical cases, not physical motion evidence.
"""
from copy import deepcopy
from dataclasses import replace
import numpy as np
import pytest
from teleop_v2.body_dynamics import BodyMeasuredGuard
from teleop_v2 import body_numeric_guard as native
from test_body_dynamics import actual,inputs
from test_body_runtime import configuration,OwnerRig


def compare(p,limits,reference,wheels,initial,first,second=None):
    python=BodyMeasuredGuard(p,limits,initial)
    compiled=BodyMeasuredGuard(p,limits,initial,backend='native_numeric_v1')
    assert python.identity!=compiled.identity
    for observation in (first,)if second is None else(first,second):
        expected=python.check(observation,reference,wheels)
        result=compiled.check(observation,reference,wheels)
        assert result.accepted==expected.accepted
        assert result.reasons==expected.reasons
        assert result.values.keys()==expected.values.keys()
        for key in expected.values:
            assert np.array_equal(result.values[key],expected.values[key]),key
    return result


def test_real_consecutive_mujoco_samples_have_identical_values_and_verdicts(actual):
    p,limits,ref,wheels,a,b,c=actual
    result=compare(p,limits,ref,wheels,a,b,c)
    assert result.accepted


@pytest.mark.parametrize('index',range(23))
@pytest.mark.parametrize('metric',['velocity','acceleration','effort'])
@pytest.mark.parametrize('offset',[-1,0,1])
def test_each_actuated_axis_at_the_original_tolerance_boundary_matches_exactly(actual,index,metric,offset):
    p,limits,ref,wheels,a,b,c=actual;o=deepcopy(c)
    dof=int(np.r_[p.body_dofs,p.wheel_dofs][index])
    if index<20:
        cap=getattr(p.limits.axes[index],metric)
        state=o.body;local=index;actuator=int(p.body_actuators[index])
    else:
        cap=getattr(limits.wheels,{'velocity':'velocity_rad_s','acceleration':'acceleration_rad_s2','effort':'effort_nm'}[metric])
        state=o.wheels;local=index-20;actuator=int(p.wheel_actuators[local])
    value=cap+1e-8
    if offset:value=np.nextafter(value,np.inf if offset>0 else -np.inf)
    if metric=='effort':
        o.original.actuator_force[actuator]=value
        (o.body_effort if index<20 else o.wheel_effort)[local]=value
        if index<14:o.original.arm_effort[index]=value
    else:
        getattr(state,metric)[local]=value
        getattr(o.original,'qvel'if metric=='velocity'else'qacc')[dof]=value
        if index<14:getattr(o.original,'arm_'+metric)[index]=value
    compare(p,limits,ref,wheels,a,b,o)


@pytest.mark.parametrize('field',['qvel','qacc'])
@pytest.mark.parametrize('dof',range(6))
@pytest.mark.parametrize('sign',[-1.,1.])
def test_every_root_axis_retains_the_same_norm_and_derivative_operations(actual,field,dof,sign):
    p,limits,ref,wheels,a,b,c=actual;o=deepcopy(c)
    getattr(o.original,field)[dof]=sign*(.30000001 if field=='qvel'else 3.00000001)
    compare(p,limits,ref,wheels,a,b,o)


@pytest.mark.parametrize('bad',['nan','shape','revision','sample_time','coherence'])
def test_native_arithmetic_cannot_bypass_existing_observation_admission(actual,bad):
    p,limits,ref,wheels,a,b,c=actual;o=deepcopy(c)
    if bad=='nan':o.original.qacc[0]=np.nan
    elif bad=='shape':o=replace(o,body_effort=np.zeros(19))
    elif bad=='revision':o=replace(o,original=replace(o.original,revision=b.original.revision))
    elif bad=='sample_time':o=replace(o,original=replace(o.original,sample_ns=b.original.sample_ns))
    else:o.body.position[0]+=.001
    result=compare(p,limits,ref,wheels,a,b,o)
    assert not result.accepted


@pytest.mark.parametrize('bound',['lower','upper'])
@pytest.mark.parametrize('index',[0,7,14,15,16,17,18,19])
def test_prismatic_and_rotary_reserves_are_preserved(actual,bound,index):
    p,limits,ref,wheels,a,b,c=actual;o=deepcopy(c)
    value=getattr(p.limits,bound)[index]+(-1e-9 if bound=='lower'else 1e-9)
    o.body.position[index]=value;o.original.qpos[p.body_qids[index]]=value
    if index<14:o.original.arm_position[index]=value
    result=compare(p,limits,ref,wheels,a,b,o)
    assert 'body_joint_reserve'in result.reasons


def test_native_caps_are_private_and_buffers_indices_and_support_are_bounded(actual):
    p,limits,ref,wheels,a,b,_=actual;module,_=native.load()
    mapping=tuple(tuple(int(x)for x in indices)for indices in
        (p.body_dofs,p.wheel_dofs,p.body_actuators,p.wheel_actuators))
    caps=np.concatenate((p.limits.array('velocity'),p.limits.array('acceleration'),p.limits.array('jerk'),
        p.limits.array('effort'),p.limits.tracking_error,p.limits.lower,p.limits.upper))
    wc=np.array([10.47,30.,240.,5.5,.15]);handle=module.prepare(mapping,caps,wc)
    args=(handle,b.body.position,b.original.qvel,b.original.qacc,b.original.actuator_force,
        ref.position,wheels.velocity,a.original.qvel,a.original.qacc,None,True)
    before=module.evaluate(*args);caps[:]=0;wc[:]=0
    assert module.evaluate(*args)==before
    with pytest.raises(ValueError):module.evaluate(*args[:-1],1)
    with pytest.raises(ValueError):module.evaluate(*args[:2],np.zeros(28),*args[3:])
    with pytest.raises(ValueError):module.evaluate(*args[:2],np.full(29,np.nan),*args[3:])
    with pytest.raises(ValueError):module.prepare((mapping[0],mapping[1],mapping[0],mapping[3]),np.ones(140),np.ones(5))


def test_missing_native_artifact_is_an_error_without_fallback(tmp_path,monkeypatch):
    monkeypatch.setattr(native,'artifact_paths',lambda:(tmp_path/'absent.so',tmp_path/'absent.json','key',{}))
    with pytest.raises(RuntimeError,match='explicit_build'):native.load()


def test_native_owner_startup_enable_latched_disable_and_fresh_enable_use_the_same_gates(configuration):
    selected=replace(configuration,guard_backend='native_numeric_v1')
    assert selected.identity!=configuration.identity
    rig=OwnerRig(selected)
    try:
        assert rig.runtime.guard.backend_diagnostics['policy']=='native_numeric_v1'
        rig.enable();rig.disable();rig.state('y',False);rig.advance(20)
        assert rig.runtime.operations.phase=='parked_disabled'
        assert not rig.runtime.plant.support_enabled
        assert not rig.runtime._guard_latched
        assert rig.state('y',True).reason=='enable_acknowledged'
        assert rig.runtime.plant.support_enabled
    finally:rig.close()
