"""Actual2ms MuJoCo support/park servos; not full owner workflow qualification."""
import json,math
import numpy as np
import pytest
from teleop_v2.body_plant import BodyPlant
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.model import PROJECT,SimulationProfile,RobotModel
from teleop_v2.motion import JointState

PARK=np.array([0,.15,0,-.1,0,0,0,0,-.15,0,.1,0,0,0,0,math.radians(78),-.3,0,0,0])


@pytest.fixture(scope='module')
def inputs():
    profile=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json')
    limits=BodyMotionProfile.load(PROJECT/'profiles/body-motion-limits-prospective.json')
    initial=np.array(json.loads((PROJECT.parents[1]/'qualification/evidence/numerics-20261016-equilibrium-diagnostic/equilibrium-initial-condition.json').read_text())['qpos'])
    source=RobotModel(profile=profile)
    qids=np.array([source.mj.joint(n).qposadr[0] for n in limits.names])
    return profile,limits,initial,qids


def plant(inputs,parked=False):
    p,limits,initial,qids=inputs;q=initial.copy()
    if parked:q[qids]=PARK
    return BodyPlant(p,limits,q,PARK)


def settle(p):
    for _ in range(500):p.step()


def test_disabled_is_actual_zero_actuator_force_and_rejects_motion(inputs):
    p=plant(inputs,True);q0=p.data.qpos.copy()
    for _ in range(500):
        obs=p.step()
        assert not obs.support_enabled
        assert np.all(obs.original.actuator_force==0)
    assert p.data.time==pytest.approx(1.) and p.revision==500
    assert max(abs(p.data.qpos-q0))<.001
    with pytest.raises(ValueError,match='disabled'):p.step(JointState.create(PARK))


@pytest.mark.parametrize('parked',[False,True])
def test_enable_installs_measured_hold_before_any_forward_or_step(inputs,parked):
    p=plant(inputs,parked);settle(p);before=p.observe();t=p.data.time
    assert p.enable_support()
    after=p.observe()
    assert np.array_equal(before.qpos,after.qpos) and p.data.time==t
    assert max(abs(after.qacc))<.01  # Reproduced pre-fix668.8rad/s² transient.
    assert max(abs(after.actuator_force))<.1  # Reproduced pre-fix100Nm zero target.
    held=after.qpos[p.body_qids].copy()
    for _ in range(150):p.step()
    assert max(abs(p.data.qpos[p.body_qids]-held))<.0002
    assert not p.enable_support()  # An old target cannot be re-admitted.
    if parked:
        assert p.data.qpos[p.body_qids[15]]==pytest.approx(math.radians(78),abs=.0002)


def test_disable_away_from_park_keeps_support(inputs):
    p=plant(inputs);settle(p);assert p.enable_support()
    assert not p.disable_at_park() and p.support_enabled
    assert np.any(p.model.mj.actuator_gainprm)


def test_parked_disable_observed_separately_and_reenable_freezes_current_pose(inputs):
    p=plant(inputs,True);settle(p);assert p.enable_support()
    for _ in range(150):p.step()
    assert p.disable_at_park()
    for _ in range(150):
        measured=p.step();assert np.all(measured.original.actuator_force==0)
    before=p.data.qpos.copy();assert p.enable_support()
    assert np.array_equal(p.data.qpos,before)
    measured=p.step();assert max(abs(measured.body.position-before[p.body_qids]))<.00001


@pytest.mark.parametrize('field,value',[('position',[0]*14),('velocity',[float('nan')]*20),
    ('velocity',[10]*20),('acceleration',[1000]*20)])
def test_invalid_body_reference_rejected_without_advancing_physics(inputs,field,value):
    p=plant(inputs);settle(p);assert p.enable_support()
    state=JointState.create(p.data.qpos[p.body_qids]);object.__setattr__(state,field,np.array(value))
    before=p.observe()
    with pytest.raises(ValueError):p.step(state)
    assert p.data.time==before.simulation_time_s and np.array_equal(p.data.qpos,before.qpos)


def test_prospective_model_caps_and_identity_are_explicit_and_private(inputs):
    p=plant(inputs);other=RobotModel(profile=inputs[0]);m=p.model.mj
    base=np.r_[p.body_actuators[17:],p.wheel_actuators]
    assert np.array_equal(m.actuator_forcerange[base],np.tile([-5.5,5.5],(6,1)))
    assert p.model.identity!=other.identity
    assert np.any(other.mj.actuator_gainprm) and np.all(m.actuator_gainprm==0)
    assert 'compiled_sha256' in p.actuation_policy and p.actuation_policy['body_limits']==inputs[1].identity


@pytest.mark.parametrize('method,args',[
    ('configure_neck',(None,)),('measured_constraints',()),
    ('measurement_constraints',([0]*14,[0]*14,[0]*14,[0]*23,[0]*14))])
def test_old_arm_only_guard_or_independent_neck_adapter_cannot_admit_body(inputs,method,args):
    p=plant(inputs);before=p.observe()
    with pytest.raises(RuntimeError,match='body_reference_already_owns|complete_body_wheel_and_root_guard'):
        getattr(p,method)(*args)
    assert p.data.time==before.simulation_time_s and np.array_equal(p.data.qpos,before.qpos)
