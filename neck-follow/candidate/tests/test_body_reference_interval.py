"""Actual actuator reference-time continuity, no runtime/lease grant."""
import numpy as np
import mujoco
import pytest
from teleop_v2.body_plant import BodyPlant
from teleop_v2.motion import JointState,MotionGenerator
from test_body_plant import inputs,PARK,settle

CURRENT='current_reference_interval_v1'


def create(inputs,policy=CURRENT):
    profile,limits,q,_=inputs
    p=BodyPlant(profile,limits,q,PARK,timing_policy=policy)
    settle(p)
    assert p.enable_support()
    return p


def hold(p):
    return JointState.create(p.data.qpos[p.body_qids]),JointState.create(p.data.qpos[p.wheel_qids])


def test_current_policy_is_explicit_and_rejects_ambiguous_held_sample_api(inputs):
    p=create(inputs);body,wheel=hold(p);before=p.data.time
    assert p.actuation_policy['timing']==CURRENT
    with pytest.raises(ValueError,match='explicit_current_reference_interval'):
        p.step(body,wheel)
    assert p.data.time==before
    other=create(inputs,'held_sample_v1')
    assert other.model.identity!=p.model.identity
    with pytest.raises(ValueError,match='enabled_current_reference_interval'):
        other.advance_interval(body,body,wheel,wheel)


@pytest.mark.parametrize('fault',['position','velocity','acceleration','wheel_position','wheel_velocity'])
def test_bad_end_is_rejected_before_any_control_or_actual_state_change(inputs,fault):
    p=create(inputs);body,wheel=hold(p)
    end=JointState.create(body.position);wend=JointState.create(wheel.position)
    if fault.startswith('wheel_'):getattr(wend,fault[6:])[0]=np.nan
    else:getattr(end,fault)[0]=np.nan
    before=p.observe();control=p.data.ctrl.copy()
    with pytest.raises(ValueError):p.advance_interval(body,end,wheel,wend)
    assert p.data.time==before.simulation_time_s and p.revision==before.revision
    assert np.array_equal(p.data.qpos,before.qpos)and np.array_equal(p.data.ctrl,control)


def test_hold_interval_is_continuous_and_saved_reference_cannot_be_mutated(inputs):
    p=create(inputs);body,wheel=hold(p)
    end=JointState.create(body.position);observed=p.advance_interval(body,end,wheel,wheel)
    assert observed.original.simulation_time_s==pytest.approx(1.002)
    assert observed.original.revision==501
    # The accepted end state is privately copied; a caller cannot rewrite it.
    end.position[0]+=.001
    with pytest.raises(ValueError,match='start_discontinuous'):
        p.advance_interval(end,end,wheel,wheel)
    assert p.data.time==pytest.approx(1.002)
    p.advance_interval(body,body,wheel,wheel)
    assert p.data.time==pytest.approx(1.004)


def test_actual_torso_profile_removes_one_step_phase_lead_and_keeps_coherent_forces(inputs):
    old=create(inputs,'held_sample_v1');p=create(inputs)
    state,wheel=hold(p);goal=state.position.copy();goal[16]+=.02
    path=MotionGenerator(inputs[1]).propose(state,goal)
    assert path is not None
    old_error=[];new_error=[];new_v=[];new_a=[]
    start=state
    for i in range(int(np.ceil((path.duration+.3)/.002))):
        end=path.sample(min((i+1)*.002,path.duration))
        if (i+1)*.002>=path.duration:end=JointState.create(end.position)
        before=p.data.qpos.copy();measured=p.advance_interval(start,end,wheel,wheel)
        legacy=old.step(end,wheel)
        old_error.append(abs(legacy.body.position[16]-end.position[16]))
        new_error.append(abs(measured.body.position[16]-end.position[16]))
        new_v.append(measured.body.velocity.copy());new_a.append(measured.body.acceleration.copy())
        assert measured.original.revision==501+i
        assert np.array_equal(measured.original.qpos,p.data.qpos)
        assert np.array_equal(measured.original.qacc,p.data.qacc)
        assert np.array_equal(measured.original.actuator_force,p.data.actuator_force)
        assert np.max(abs(measured.body_effort))<=100+1e-8
        start=end
    # Pre-fix40um lead is v_ref*.002. No sample or threshold is redefined.
    assert max(old_error)>3.5e-5
    assert max(new_error)<max(old_error)/4
    v=np.array(new_v);a=np.array(new_a)
    assert max(abs(np.diff(v[:,16])/.002))<inputs[1].axes[16].acceleration
    assert max(abs(np.diff(a[:,16])/.002))<inputs[1].axes[16].jerk


@pytest.mark.parametrize('policy,expected_exact',[
    ('current_reference_interval_v1',False),('observed_control_interval_v2',True)])
def test_next_interval_integrates_the_control_from_the_actual_observed_state(inputs,policy,expected_exact):
    profile,limits,q,_=inputs
    p=BodyPlant(profile,limits,q,PARK,timing_policy=policy,
        coupling_policy='measured_root_wheel_coupling_v1')
    settle(p);assert p.enable_support();body,wheel=hold(p)
    wheel_origin=wheel.position.copy();oracle=mujoco.MjData(p.model.mj);exact=[]
    for step in range(1,101):
        # Actual acceleration through the source contacts, with unchanged
        # gains/inertias. Native integration of the complete observed state
        # is an independent oracle for the next qpos/qvel, before END control.
        t=step*.002
        end=JointState.create(wheel_origin+10*t**3/6,np.full(3,10*t*t/2),np.full(3,10*t))
        mujoco.mj_copyData(oracle,p.model.mj,p.data)
        mujoco.mj_step(p.model.mj,oracle)
        measured=p.advance_interval(body,body,wheel,end);wheel=end
        exact.append(np.array_equal(measured.original.qpos,oracle.qpos)and
            np.array_equal(measured.original.qvel,oracle.qvel))
    assert all(exact)is expected_exact
