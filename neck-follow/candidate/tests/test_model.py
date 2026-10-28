import copy
import importlib.util
import json
from pathlib import Path
import time

import mujoco
import numpy as np
import pinocchio as pin
import pytest

from teleop_v2.model import ArmIK, PROJECT, RobotModel, SimulationProfile
from teleop_v2.plant import MujocoPlant


@pytest.fixture(scope="module")
def model():
    return RobotModel()


def test_model_preserves_source_dynamics_and_contacts(model):
    original = mujoco.MjModel.from_xml_path(model.manifest["model_root"] + "/scene.xml")
    for field in ("body_mass", "body_inertia", "body_ipos", "body_iquat", "body_gravcomp", "jnt_range", "actuator_forcerange", "actuator_gainprm", "exclude_signature"):
        np.testing.assert_array_equal(getattr(original, field), getattr(model.mj, field))
    assert model.mj.neq == original.neq == 0
    assert model.mj.joint("root").type[0] == mujoco.mjtJoint.mjJNT_FREE
    assert model.mj.ngeom - original.ngeom == 594


@pytest.mark.parametrize("corrupt", ["nan", "duplicate", "reserve", "expiry", "effort"])
def test_profile_rejects_malformed_contract(tmp_path, corrupt):
    raw = copy.deepcopy(SimulationProfile.load().raw)
    if corrupt == "nan": raw["joints"][0]["jerk_rad_s3"] = float("nan")
    if corrupt == "duplicate": raw["joints"][1]["name"] = raw["joints"][0]["name"]
    if corrupt == "reserve": raw["joint_reserve_rad"] = .001
    if corrupt == "expiry": raw["max_pursuit_s"] = .25
    if corrupt == "effort": raw["joints"][0]["effort_nm"] = -1
    path = tmp_path / "profile.json"
    path.write_text(json.dumps(raw))
    with pytest.raises(ValueError): SimulationProfile.load(path)


@pytest.mark.parametrize("capabilities", [None, [], ["neck"], ["left_arm"],
    ["left_arm", "right_arm", "torso"], ["left_arm", "left_arm", "right_arm"],
    "left_arm,right_arm", ["left_arm", {}], ["left_arm", True]])
def test_arm_profile_rejects_missing_or_unimplemented_capabilities(tmp_path, capabilities):
    raw = copy.deepcopy(SimulationProfile.load().raw)
    if capabilities is None:
        del raw["enabled_capabilities"]
    else:
        raw["enabled_capabilities"] = capabilities
    path = tmp_path / "profile.json"
    path.write_text(json.dumps(raw))
    with pytest.raises(ValueError, match="supported left and right arm"):
        SimulationProfile.load(path)


def test_capability_declaration_order_does_not_change_joint_order(tmp_path):
    raw = copy.deepcopy(SimulationProfile.load().raw)
    raw["enabled_capabilities"].reverse()
    path = tmp_path / "profile.json"
    path.write_text(json.dumps(raw))
    assert SimulationProfile.load(path).names == SimulationProfile.load().names


@pytest.mark.parametrize("invalid", [True, "0.0003", None, 0., -.0003, .00029999, float("nan"), float("inf")])
def test_chassis_floor_minimum_cannot_be_weakened_or_nonfinite(tmp_path, invalid):
    raw = copy.deepcopy(SimulationProfile.load().raw)
    raw["chassis_floor_clearance_m"] = invalid
    path = tmp_path / "profile.json"
    path.write_text(json.dumps(raw))
    with pytest.raises(ValueError):
        SimulationProfile.load(path)


def test_legacy_profile_retains_general_chassis_clearance(tmp_path):
    raw = copy.deepcopy(SimulationProfile.load().raw)
    assert raw["clearance_m"] == .004 and raw["chassis_floor_clearance_m"] == .0003
    del raw["chassis_floor_clearance_m"]
    path = tmp_path / "legacy.json"
    path.write_text(json.dumps(raw))
    assert SimulationProfile.load(path).chassis_floor_clearance == .004


@pytest.mark.parametrize("field,invalid", [("ik_position_tolerance_m", .00101),
    ("ik_rotation_tolerance_rad", np.deg2rad(.501)), ("ik_position_tolerance_m", "0.0001"),
    ("ik_position_tolerance_m", 0.), ("ik_rotation_tolerance_rad", float("nan"))])
def test_ik_tolerance_must_be_explicit_finite_narrowing(tmp_path, field, invalid):
    raw = copy.deepcopy(SimulationProfile.load().raw)
    raw[field] = invalid
    path = tmp_path / "profile.json"
    path.write_text(json.dumps(raw))
    with pytest.raises(ValueError):
        SimulationProfile.load(path)


def test_explicit_tight_ik_moves_small_goal_while_default_retains_original_tolerance(model):
    from types import SimpleNamespace
    qpos = MujocoPlant(model).observe().qpos
    goal = model.wrist_poses(qpos)["left"].copy()
    goal.translation[2] += .0004
    unchanged = ArmIK(model).solve(qpos, {"left": goal}, active_sides=("left",))
    assert unchanged.converged and unchanged.iterations == 0
    np.testing.assert_array_equal(unchanged.positions, qpos[model.qpos_ids])
    raw = copy.deepcopy(model.profile.raw)
    raw.update(ik_position_tolerance_m=.0001, ik_rotation_tolerance_rad=np.deg2rad(.05))
    configured = SimpleNamespace(**vars(model))
    configured.profile = SimulationProfile(raw)
    configured.configuration = model.configuration
    result = ArmIK(configured).solve(qpos, {"left": goal}, active_sides=("left",))
    assert result.converged and result.iterations > 0
    assert result.errors["left"][0] < .0001
    assert np.max(abs(result.positions[:7] - unchanged.positions[:7])) > 1e-5
    np.testing.assert_array_equal(result.positions[7:], unchanged.positions[7:])


def test_asset_mismatch_fails_before_model_construction(tmp_path, model):
    raw = copy.deepcopy(model.manifest)
    raw["files"][str(Path(raw["model_root"]) / "scene.xml")] = "0" * 64
    path = tmp_path / "manifest.json"
    path.write_text(json.dumps(raw))
    with pytest.raises(ValueError, match="hash mismatch"): RobotModel(path)


def test_signed_fk_and_tcp_match_independent_mujoco(model):
    plant = MujocoPlant(model)
    qpos = plant.observe().qpos
    rng = np.random.default_rng(16016)
    for _ in range(12):
        q = qpos.copy()
        q[model.qpos_ids] += rng.uniform(-.12, .12, 14)
        q[model.mj.joint("TwC").qposadr[0]] += .05
        data = mujoco.MjData(model.mj)
        data.qpos[:] = q  # FK oracle only, not plant actuation.
        mujoco.mj_kinematics(model.mj, data)
        base = data.body("base_link")
        base_R = base.xmat.reshape(3, 3)
        for side, pose in model.wrist_poses(q).items():
            site = data.site("hand_" + side + "_tcp")
            np.testing.assert_allclose(base.xpos + base_R @ pose.translation, site.xpos, atol=1e-6, rtol=0)
            np.testing.assert_allclose(base_R @ pose.rotation, site.xmat.reshape(3, 3), atol=1e-5, rtol=0)


def test_f10_old_simulation_order_reproduced_and_candidate_skips_reached_arm(model, monkeypatch):
    import hashlib
    path = PROJECT / "qualification/fixtures/f10-historical/pinocchio_ik.py"
    recorded = json.loads(path.with_name("source.json").read_text())
    raw = path.read_bytes()
    assert hashlib.sha256(raw).hexdigest() == recorded["sha256"]
    spec = importlib.util.spec_from_file_location("historical_sim_ik", path)
    old = importlib.util.module_from_spec(spec)
    exec(compile(raw, str(path), "exec"), old.__dict__)
    instance = object.__new__(old.PinocchioIK)
    instance.model, instance.data = model.pin, model.pin.createData()
    instance.frames, instance.vids = model.frames, model.pin_vids
    qpos = MujocoPlant(model).observe().qpos
    goals = model.wrist_poses(qpos)
    original = pin.Jlog6
    calls = []
    def near_zero_derivative(transform):
        residual = np.linalg.norm(pin.log6(transform).vector)
        calls.append(residual)
        if residual < 1e-10:
            raise ArithmeticError("deterministic F10 near-zero derivative fault")
        return original(transform)
    monkeypatch.setattr(pin, "Jlog6", near_zero_derivative)
    with pytest.raises(ArithmeticError, match="F10"):
        instance.errors(model.configuration(qpos), goals, True)
    calls.clear()
    result = ArmIK(model).solve(qpos, goals)
    assert result.converged and calls == []
    goals["right"].translation[0] += .003
    result = ArmIK(model).solve(qpos, goals)
    assert result.converged
    assert calls and min(calls) >= 1e-10
    np.testing.assert_array_equal(result.positions[:7], qpos[model.qpos_ids[:7]])


def test_solver_rejects_nonfinite_derivative_unreachable_and_deadline(model, monkeypatch):
    qpos = MujocoPlant(model).observe().qpos
    goals = model.wrist_poses(qpos)
    goals["left"].translation[0] += .01
    with monkeypatch.context() as ctx:
        ctx.setattr(pin, "Jlog6", lambda _: np.full((6, 6), np.nan))
        result = ArmIK(model).solve(qpos, goals)
        assert result.positions is None and result.reason == "nonfinite_derivative"
    assert ArmIK(model).solve(qpos, goals, deadline_ns=time.monotonic_ns() - 1).reason == "deadline"
    goals["left"].translation[0] += 20
    result = ArmIK(model).solve(qpos, goals)
    assert result.positions is None and not result.converged


def test_single_arm_solver_never_moves_inactive_arm(model):
    qpos = MujocoPlant(model).observe().qpos
    goals = model.wrist_poses(qpos)
    goals["left"].translation[1] += .004
    result = ArmIK(model).solve(qpos, {"left": goals["left"]}, ("left",))
    assert result.converged
    np.testing.assert_array_equal(result.positions[7:], qpos[model.qpos_ids[7:]])


def test_f08_saved_posture_is_preserved_and_bounded(model):
    fixture = json.loads((PROJECT / "qualification/fixtures/f08-recorded-posture.json").read_text())
    qpos = MujocoPlant(model).observe().qpos.copy()
    qpos[model.qpos_ids] = fixture["joint_positions"]
    qpos[model.mj.joint("NwC").qposadr[0]] = fixture["head"][0]
    qpos[model.mj.joint("NpC").qposadr[0]] = fixture["head"][1]
    qpos[:3] = fixture["base_position"]
    qpos[3:7] = np.array(fixture["base_rotation_xyzw"])[[3, 0, 1, 2]]
    for offset in (-.003, 0, .003):
        goals = model.wrist_poses(qpos)
        goals["left"].translation[0] += offset
        result = ArmIK(model).solve(qpos, goals, deadline_ns=time.monotonic_ns() + 100_000_000)
        assert result.iterations <= model.profile.raw["max_solve_iterations"]
        if result.positions is not None:
            assert np.isfinite(result.positions).all()
            assert np.all(result.positions >= model.profile.lower)
            assert np.all(result.positions <= model.profile.upper)
