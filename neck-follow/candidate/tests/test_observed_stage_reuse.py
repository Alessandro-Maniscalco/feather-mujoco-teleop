import copy
from types import SimpleNamespace
import mujoco,numpy as np,pytest
from teleop_v2.model import RobotModel,SimulationProfile,PROJECT
from teleop_v2.plant import MujocoPlant
from teleop_v2.motion import JointState
from teleop_v2.plant_pipeline import ObservedStageReuse,POLICY

@pytest.fixture(scope='module')
def models():
    old=RobotModel(profile=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-streaming-prospective.json'))
    raw=copy.deepcopy(old.profile.raw);raw['physics_observation_pipeline']=POLICY
    new=RobotModel(profile=SimulationProfile(raw));assert old.xml==new.xml
    return old,new

def pair(models):
    plants=[MujocoPlant(m)for m in models]
    for p in plants:p.observe()
    return plants

def equal(plants):
    for field in('qpos','qvel','qacc','qacc_warmstart','ctrl','act','actuator_force','qfrc_actuator','xpos','xmat','sensordata'):
        np.testing.assert_array_equal(getattr(plants[0].data,field),getattr(plants[1].data,field),err_msg=field)
    assert plants[0].data.time==plants[1].data.time and plants[0].data.ncon==plants[1].data.ncon

def test_original_integrator_and_full_post_observation_are_exact_for_changing_controls_and_external_force(models):
    plants=pair(models);initial=plants[0].observe().arm_position
    for i in range(240):
        t=i*.002;position=initial+.03*np.sin(t);reference=JointState.create(position,np.full(14,.03*np.cos(t)),np.full(14,-.03*np.sin(t)))
        for p in plants:
            p.data.qfrc_applied[6]=.01*np.sin(i*.07)
            p.data.xfrc_applied[1,0]=.02*np.cos(i*.05)
            p.step(reference)
        equal(plants)
    assert plants[1].observed_stages.reused==240 and plants[1].observed_stages.full==0

@pytest.mark.parametrize('changed',['qpos','qvel','time'])
def test_post_observation_mutation_forces_original_full_step(models,changed):
    plants=pair(models);reference=plants[0].observe().arm_position
    for p in plants:
        if changed=='time':p.data.time+=.01
        else:getattr(p.data,changed)[p.model.qpos_ids[0]if changed=='qpos'else p.model.dof_ids[0]]+=.0001
        p.step(reference)
    equal(plants);assert plants[1].observed_stages.full==1 and plants[1].observed_stages.reused==0

def test_multiple_steps_refresh_or_fall_back_without_reusing_integrated_stages(models):
    plants=pair(models);reference=plants[0].observe().arm_position
    for p in plants:p.step(reference,steps=3)
    equal(plants);assert plants[1].observed_stages.reused==1 and plants[1].observed_stages.full==2

def test_returned_observation_is_not_the_private_reuse_witness(models):
    plants=pair(models);observation=plants[1].observe();observation.qpos[:]=9
    reference=plants[0].observe().arm_position
    for p in plants:p.step(reference)
    equal(plants);assert plants[1].observed_stages.reused==1

def test_signed_zero_change_also_invalidates_the_private_exact_state_witness(models):
    plants=pair(models);reference=plants[0].observe().arm_position
    for p in plants:
        assert p.data.qvel[0]==0
        p.data.qvel[0]=-0.;p.step(reference)
    equal(plants);assert plants[1].observed_stages.full==1 and plants[1].observed_stages.reused==0

def test_changed_options_or_callbacks_reject_before_actuation(models):
    p=pair(models)[1];reference=p.observe().arm_position;before=p.data.qpos.copy();integrator=p.model.mj.opt.integrator
    try:
        p.model.mj.opt.integrator=mujoco.mjtIntegrator.mjINT_RK4
        with pytest.raises(ValueError,match='immutable'):p.step(reference)
        np.testing.assert_array_equal(p.data.qpos,before)
    finally:p.model.mj.opt.integrator=integrator
    try:
        mujoco.set_mjcb_passive(lambda m,d:None)
        with pytest.raises(ValueError,match='callbacks'):p.step(reference)
        np.testing.assert_array_equal(p.data.qpos,before)
    finally:mujoco.set_mjcb_passive(None)

@pytest.mark.parametrize('field',['nplugin','nflex','nmocap'])
def test_unqualified_model_features_reject(models,field):
    m=models[1].mj;values={k:getattr(m,k)for k in('nplugin','nflex','nmocap')};values[field]=1
    with pytest.raises(ValueError,match='declared_observed_stage_model'):ObservedStageReuse(SimpleNamespace(opt=m.opt,**values))

def test_new_profile_changes_no_motion_freshness_or_camera_setting():
    old=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-streaming-prospective.json').raw
    new=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-reused-forward-prospective.json').raw
    assert {k for k in old.keys()|new.keys()if old.get(k)!=new.get(k)}=={'identity','physics_observation_pipeline'}

@pytest.mark.parametrize('bad',[None,False,'skip-measurement','reuse-any-state'])
def test_unknown_or_implicit_pipeline_policy_rejects_before_model_initialization(tmp_path,bad):
    import json
    raw=copy.deepcopy(SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-reused-forward-prospective.json').raw)
    raw['physics_observation_pipeline']=bad;p=tmp_path/'profile.json';p.write_text(json.dumps(raw))
    with pytest.raises(ValueError,match='explicit_physics_observation_pipeline'):SimulationProfile.load(p)
