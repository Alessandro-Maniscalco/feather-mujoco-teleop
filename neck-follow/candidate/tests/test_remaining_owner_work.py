"""Exact ctrl-only staging and immutable programme reuse; no timing admission."""
import numpy as np
import mujoco
import pytest
from test_simple_body_runtime import configuration
from test_target_references import profile,ROOT
from teleop_v2.motion import JointState
from teleop_v2.target_references import TargetExecutor,TargetWheelReferences
from teleop_v2.body_groups import GroupProfile
from teleop_v2.body_dynamics import DynamicsLimits

@pytest.mark.parametrize("enabled",(False,True))
def test_ctrl_only_forward_skip_preserves_all_active_dynamics_and_sensors(configuration,enabled):
    plant=configuration.plant();m=plant.model.mj;d=plant.data
    for _ in range(100):plant.step()
    if enabled:assert plant.enable_support()
    rng=np.random.default_rng(1729)
    fields=("qpos","qvel","qacc","qacc_warmstart","qfrc_bias","qfrc_gravcomp","qfrc_actuator","qfrc_constraint","qfrc_smooth","actuator_force","actuator_length","actuator_velocity","sensordata","xpos","xmat","geom_xpos","geom_xmat","site_xpos","site_xmat","cvel","cacc","cfrc_int","cfrc_ext","efc_force","efc_state","efc_b","efc_vel","efc_pos")
    for _ in range(40):
        mujoco.mj_forward(m,d)
        full=mujoco.MjData(m);skip=mujoco.MjData(m)
        mujoco.mj_copyData(full,m,d);mujoco.mj_copyData(skip,m,d)
        control=rng.uniform(plant.control_lower,plant.control_upper)
        full.ctrl[:]=skip.ctrl[:]=control
        mujoco.mj_forward(m,full)
        mujoco.mj_forwardSkip(m,skip,mujoco.mjtStage.mjSTAGE_VEL,0)
        for field in fields:np.testing.assert_array_equal(getattr(full,field),getattr(skip,field),err_msg=field)
        d.ctrl[:]=control;mujoco.mj_step(m,d)

def test_scoped_brake_probe_is_the_exact_programme_adopted_after_refusal(profile):
    r=TargetExecutor(JointState.create([0.,1.]),GroupProfile(profile,"head"));now=1000000000
    r.replace([.3,1.],now+200000000,now)
    for _ in range(30):r.preview(now+2000000);r.adopt();now+=2000000
    candidate=r.preview_brake();prepared=r._prepared_brake[1]
    repeated=r.preview_brake();assert r._prepared_brake[1]is prepared and r.mode=="pursuit"
    for k in("position","velocity","acceleration"):np.testing.assert_array_equal(getattr(repeated,k),getattr(candidate,k))
    r.brake();assert r._brake is prepared
    actual=r.preview(now+2000000)
    for k in("position","velocity","acceleration"):np.testing.assert_array_equal(getattr(candidate,k),getattr(actual,k))

def test_ordinary_adoption_invalidates_prepared_brake_origin(profile):
    r=TargetExecutor(JointState.create([0.,1.]),GroupProfile(profile,"head"));now=1000000000
    r.replace([.3,1.],now+200000000,now)
    r.preview(now+2000000);r.adopt();r.preview_brake();old=r._prepared_brake[1]
    r.preview(now+4000000);r.adopt();r.brake()
    assert r._brake is not old

def test_proportional_wheel_probe_retains_the_exact_original_programme():
    limits=DynamicsLimits.load(ROOT/"profiles/body-dynamics-proportional-wheels-jerk480-root120-linear24-prospective.json").wheels
    r=TargetWheelReferences(JointState.create([0.,0.,0.]),limits);now=1000000000
    r.replace([1.,.5,-.25],now+200000000,now)
    for _ in range(60):r.preview(now+2000000);r.adopt(now+2000000);now+=2000000
    expected=r.preview_with_brake();path=r.reference._prepared_brake[1]
    repeated=r.preview_with_brake();assert r.reference._prepared_brake[1]is path and r.reference.mode=="pursuit"
    r.brake();assert r.reference._brake is path
    actual=r.preview(now+2000000)
    for key in("position","velocity","acceleration"):
        np.testing.assert_array_equal(getattr(actual,key),getattr(expected,key))
        np.testing.assert_array_equal(getattr(actual,key),getattr(repeated,key))
