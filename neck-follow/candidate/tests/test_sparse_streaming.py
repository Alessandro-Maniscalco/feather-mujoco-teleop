"""Preserve the reproduced component backstep before changing streaming policy."""
import hashlib
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

from teleop_v2.model import PROJECT, RobotModel, SimulationProfile
from teleop_v2.motion import JointState, MotionGenerator, ReferenceExecutor


_spec=importlib.util.spec_from_file_location("sparse_fixture",PROJECT/"qualification/run_sparse_streaming.py")
fixture_module=importlib.util.module_from_spec(_spec);_spec.loader.exec_module(fixture_module)


@pytest.fixture(autouse=True, params=("qualification_prototype", "integrated_candidate"))
def both_explicit_rate_implementations(monkeypatch, request):
    if request.param == "integrated_candidate":
        from teleop_v2.rate_policy import cartesian_rate, rate_path
        monkeypatch.setattr(fixture_module, "rate_path", rate_path)
        monkeypatch.setattr(fixture_module, "cartesian_rate", lambda model, qpos, side, goal, linear, angular=None:
            cartesian_rate(model, qpos, side, goal, linear, np.zeros(3) if angular is None else angular))


@pytest.fixture
def selected_profile():
    return SimulationProfile.load(PROJECT/"qualification/evidence/numerics-20261016-reference-reserve-v5-profile/NONCONFORMING-profile.json")


def test_saved_irregular_retarget_reverses_despite_forward_goal_and_valid_limits():
    fixture=json.loads((Path(__file__).parent/"fixtures/irregular_retarget.json").read_text())
    profile_path=PROJECT/"qualification/evidence/numerics-20261016-reference-reserve-v5-profile/NONCONFORMING-profile.json"
    assert hashlib.sha256(profile_path.read_bytes()).hexdigest()==fixture["profile_sha256"]
    profile=SimulationProfile.load(profile_path)
    model=RobotModel(profile=profile)
    state=JointState.create(fixture["position"][:7],fixture["velocity"][:7],fixture["acceleration"][:7])
    path=MotionGenerator(profile.for_side("left")).propose(state,fixture["target"][:7]).export()
    np.testing.assert_allclose(path.sample(0).position,state.position,atol=1e-12,rtol=0)
    np.testing.assert_allclose(path.sample(0).velocity,state.velocity,atol=1e-12,rtol=0)
    np.testing.assert_allclose(path.sample(0).acceleration,state.acceleration,atol=1e-12,rtol=0)
    lower,upper,v,a,j=path.extrema()
    assert np.all(lower>=profile.lower[:7]) and np.all(upper<=profile.upper[:7])
    assert np.all(v<=profile.reference_velocity[:7]+1e-12)
    assert np.all(a<=profile.reference_acceleration[:7]+1e-12)
    assert np.all(j<=profile.reference_jerk[:7]+1e-12)
    q=np.asarray(fixture["qpos"])
    q[model.qpos_ids]=fixture["position"]
    before=model.wrist_poses(q)["left"].translation[2]
    q[model.qpos_ids[:7]]=fixture["target"][:7]
    target=model.wrist_poses(q)["left"].translation[2]
    assert target-before>.0004
    z=[]
    for t in np.arange(0.,.152,.002):
        q[model.qpos_ids[:7]]=path.sample(t).position
        z.append(model.wrist_poses(q)["left"].translation[2])
    speed=np.diff(z)/.002
    # A witnessed known failure: bounded joints and C2 continuity do not imply
    # forward Cartesian progress under a discontinuous commit cadence.
    assert speed.min()<-.001
    assert (speed<0).sum()>20
    assert fixture["commit_ns"]-fixture["source_original_ns"]<200_000_000


@pytest.mark.parametrize("mode",["hold","pursuit","braking"])
def test_component_forecast_matches_current_runtime_without_importing_runtime_in_runner(mode,selected_profile):
    from teleop_v2.runtime import future_path
    profile=selected_profile.for_side("left")
    owner=ReferenceExecutor(np.array([-.4,.2,0.,-1.4,0.,0.,0.]),profile)
    if mode!="hold":
        goal=owner.state.position.copy();goal[0]+=.003
        owner.commit(MotionGenerator(profile).propose(owner.state,goal).export(),100_000_000)
        owner.advance(.01,10_000_000);owner.advance(.01,20_000_000)
        if mode=="braking":owner.brake();owner.advance(.01,30_000_000)
    for delay in (0.,.02,.15,.7):
        actual=fixture_module.future_path(owner,delay,30_000_000)
        expected=future_path(owner,delay,30_000_000)
        assert actual.to_dict()==expected.to_dict()


@pytest.mark.parametrize("horizon",[.001,.18,.2])
@pytest.mark.parametrize("moving",[False,True])
def test_rate_reference_keeps_origin_limits_and_explicit_rest_tail(horizon,moving,selected_profile):
    profile=selected_profile.for_side("left")
    state=JointState.create([-.4,.2,0.,-1.4,0.,0.,0.],
                            [.002,-.001,.001,0.,0.,0.,0.] if moving else None,
                            [.04,-.02,.03,0.,0.,0.,0.] if moving else None)
    path=fixture_module.rate_path(MotionGenerator(profile),state,np.array([.008,-.003,.002,0.,0.,0.,0.]),horizon)
    assert fixture_module.same_state(path.sample(0),state)
    assert path.duration>=horizon
    assert path.duration<=horizon+profile.raw["max_brake_s"]
    end=path.sample(path.duration)
    np.testing.assert_allclose(end.velocity,0.,atol=1e-9,rtol=0)
    np.testing.assert_allclose(end.acceleration,0.,atol=1e-9,rtol=0)
    _,_,v,a,j=path.extrema()
    assert np.all(v<=profile.reference_velocity+1e-10)
    assert np.all(a<=profile.reference_acceleration+1e-10)
    assert np.all(j<=profile.reference_jerk+1e-10)


@pytest.mark.parametrize("horizon",[-.1,0.,.200001,float("inf"),float("nan")])
def test_rate_reference_refuses_invalid_or_extended_pursuit(horizon,selected_profile):
    profile=selected_profile.for_side("left")
    assert fixture_module.rate_path(MotionGenerator(profile),JointState.create([-.4,.2,0.,-1.4,0.,0.,0.]),np.zeros(7),horizon) is None


@pytest.mark.parametrize("axis",range(3))
@pytest.mark.parametrize("sign",[-1,1])
def test_resolved_rate_uses_metres_in_current_base_frame(axis,sign,selected_profile):
    from teleop_v2.plant import MujocoPlant
    model=RobotModel(profile=selected_profile);plant=MujocoPlant(model)
    q=plant.observe(0).qpos;pose=model.wrist_poses(q)["left"]
    goal=pose.copy();goal.translation[axis]+=sign*.001
    v=fixture_module.cartesian_rate(model,q,"left",goal,np.zeros(3))
    moved=q.copy();moved[model.qpos_ids[:7]]+=v*1e-5
    velocity=(model.wrist_poses(moved)["left"].translation-pose.translation)/1e-5
    assert sign*velocity[axis]>.0035
    assert np.linalg.norm(velocity)<.0041
    q[:3]+=[1.,-2.,.5];q[3:7]=[np.cos(.3),0.,0.,np.sin(.3)]
    np.testing.assert_array_equal(fixture_module.cartesian_rate(model,q,"left",goal,np.zeros(3)),v)


@pytest.mark.parametrize("axis",range(3))
@pytest.mark.parametrize("sign",[-1,1])
def test_angular_feedforward_matches_finite_fk_spatial_base_units(axis,sign,selected_profile):
    import pinocchio as pin
    from teleop_v2.plant import MujocoPlant
    model=RobotModel(profile=selected_profile);plant=MujocoPlant(model)
    q=plant.observe(0).qpos;pose=model.wrist_poses(q)["left"]
    angular=np.zeros(3);angular[axis]=sign*.02
    v=fixture_module.cartesian_rate(model,q,"left",pose,np.zeros(3),angular)
    moved=q.copy();moved[model.qpos_ids[:7]]+=v*1e-5
    achieved=model.wrist_poses(moved)["left"]
    actual=pin.log3(achieved.rotation@pose.rotation.T)/1e-5
    assert sign*actual[axis]>.018
    assert np.linalg.norm(actual-angular)<.002
    assert np.linalg.norm((achieved.translation-pose.translation)/1e-5)<.0001
