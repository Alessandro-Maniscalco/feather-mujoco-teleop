import copy
from types import SimpleNamespace

import mujoco
import numpy as np
import pytest

from teleop_v2.model import RobotModel, SimulationProfile
from teleop_v2.motion import JointState, MotionGenerator, PolynomialPhase, PolynomialTrajectory
from teleop_v2.planner import CollisionValidator
from teleop_v2.planner import PathCertificate
from teleop_v2.plant import MujocoPlant


@pytest.fixture(scope="module")
def model():
    return RobotModel()


def test_recorded_measurement_limits_do_not_reacquire_or_renew_sample(model,monkeypatch):
    plant=MujocoPlant(model);obs=plant.observe()
    expected=plant.measured_constraints();sample=obs.sample_ns
    def forbidden(*args,**kwargs):raise AssertionError('recorded check acquired new dynamics')
    monkeypatch.setattr(plant,'observe',forbidden)
    assert plant.measurement_constraints(obs.arm_position,obs.arm_velocity,obs.arm_acceleration,
        obs.actuator_force,obs.arm_effort)==expected
    assert obs.sample_ns==sample


@pytest.mark.parametrize('field,check',[(0,'joint_reserve'),(1,'velocity'),(2,'acceleration'),(3,'source_effort'),(4,'joint_effort')])
def test_recorded_constraints_reject_nonfinite_and_wrong_shape(model,field,check):
    plant=MujocoPlant(model);obs=plant.observe()
    values=[v.copy() for v in (obs.arm_position,obs.arm_velocity,obs.arm_acceleration,obs.actuator_force,obs.arm_effort)]
    index=int(np.flatnonzero(plant.force_limited)[0]) if field==3 else 0
    values[field][index]=float('nan')
    assert plant.measurement_constraints(*values)[check] is False
    values[field]=values[field][:-1]
    with pytest.raises(ValueError,match='dimensions'):plant.measurement_constraints(*values)


def test_actual_actuator_step_is_not_qpos_teleport_and_effort_stays_capped(model):
    # Component characterization bypasses motion admission and cannot pass G1.
    plant = MujocoPlant(model)
    initial = plant.observe()
    requested = initial.arm_position.copy()
    requested[0] += .001
    observed = plant.step(requested)
    assert not np.array_equal(initial.arm_position, observed.arm_position)
    assert abs(observed.arm_position[0] - requested[0]) > .0009
    assert observed.revision == initial.revision + 1
    assert observed.simulation_time_s == pytest.approx(.002)
    assert plant.measured_constraints()["source_effort"]
    snapshot = observed.qpos.copy()
    plant.step(requested)
    np.testing.assert_array_equal(observed.qpos, snapshot)


def test_observation_wrist_fk_is_coherent_with_post_step_qpos(model):
    plant = MujocoPlant(model)
    initial = plant.observe()
    target = initial.arm_position.copy()
    target[0] += .001
    observation = plant.step(target, steps=5)
    independent = mujoco.MjData(model.mj)
    independent.qpos[:] = observation.qpos
    mujoco.mj_kinematics(model.mj, independent)
    for side, (position, rotation) in observation.wrists.items():
        site = independent.site("hand_" + side + "_tcp")
        np.testing.assert_allclose(position, site.xpos, atol=1e-12)
        np.testing.assert_allclose(rotation, site.xmat.reshape(3, 3), atol=1e-12)
    np.testing.assert_allclose(observation.arm_effort, plant.data.qfrc_actuator[model.dof_ids], atol=1e-12)
    assert plant.measured_constraints()["joint_effort"]


def test_observe_refreshes_external_fixture_state_even_at_same_revision(model):
    plant = MujocoPlant(model)
    previous = plant.observe(1)
    plant.data.qpos[model.qpos_ids[0]] += .001
    plant.data.qvel[model.dof_ids[0]] = .003
    plant.data.ctrl[model.actuator_ids[0]] += .002
    independent = mujoco.MjData(model.mj)
    mujoco.mj_copyData(independent, model.mj, plant.data)
    mujoco.mj_forward(model.mj, independent)
    observed = plant.observe(2)
    assert observed.revision == previous.revision
    assert not np.array_equal(observed.qacc, previous.qacc)
    np.testing.assert_array_equal(observed.qacc, independent.qacc)
    np.testing.assert_array_equal(observed.actuator_force, independent.actuator_force)
    np.testing.assert_array_equal(observed.arm_effort, independent.qfrc_actuator[model.dof_ids])
    for side, (position, rotation) in observed.wrists.items():
        site = independent.site("hand_" + side + "_tcp")
        np.testing.assert_array_equal(position, site.xpos)
        np.testing.assert_array_equal(rotation, site.xmat.reshape(3, 3))


def test_cached_servo_constants_preserve_source_control_law(model):
    plant = MujocoPlant(model)
    position = plant.observe().arm_position + np.linspace(-.001, .001, 14)
    velocity = np.linspace(-.01, .01, 14)
    expected = plant.hold.copy()
    expected[model.actuator_ids] = position
    m = model.mj
    residual = plant.data.qfrc_bias[plant.position_dofs] - plant.data.qfrc_gravcomp[plant.position_dofs]
    expected[plant.position_actuators] += residual / m.actuator_gainprm[plant.position_actuators, 0]
    expected[model.actuator_ids] += (-m.actuator_biasprm[model.actuator_ids, 2]
        / m.actuator_gainprm[model.actuator_ids, 0]) * velocity
    expected = np.clip(expected, m.actuator_ctrlrange[:, 0], m.actuator_ctrlrange[:, 1])
    plant.step(JointState.create(position, velocity))
    np.testing.assert_array_equal(plant.data.ctrl, expected)


def test_observation_base_tcp_transform_matches_fk_for_moved_asymmetric_scene(model):
    plant = MujocoPlant(model)
    root_joint = model.mj.joint("root")
    address = int(root_joint.qposadr[0])
    plant.data.qpos[address:address+3] += [.12, -.07, .08]
    axis = np.array([1., -2., 3.]) / np.sqrt(14.)
    plant.data.qpos[address+3:address+7] = np.r_[np.cos(.17), np.sin(.17)*axis]
    plant.data.qpos[model.qpos_ids] += np.linspace(-.04, .04, 14)
    plant.data.joint("TwC").qpos[0] += .03
    observation = plant.observe()
    for side, expected in model.wrist_poses(observation.qpos).items():
        position, rotation = observation.wrist_in_base(side)
        np.testing.assert_allclose(position, expected.translation, atol=1e-6, rtol=0)
        np.testing.assert_allclose(rotation, expected.rotation, atol=1e-5, rtol=0)
    base = plant.data.body("base_link")
    np.testing.assert_array_equal(observation.base_position, base.xpos)
    np.testing.assert_array_equal(observation.base_rotation, base.xmat.reshape(3, 3))
    saved = observation.base_position.copy()
    plant.data.qpos[address] += .01
    plant.observe()
    np.testing.assert_array_equal(observation.base_position, saved)


def test_invalid_reference_rejects_without_mutating_plant(model):
    plant = MujocoPlant(model)
    initial = plant.observe()
    for target in [np.full(14, np.nan), model.profile.upper + .001]:
        with pytest.raises(ValueError): plant.step(target)
        np.testing.assert_array_equal(plant.observe().qpos, initial.qpos)
        assert plant.revision == 0


def test_baseline_detects_unbraced_startup_acceleration_failure(model):
    plant = MujocoPlant(model)
    hold = plant.observe().arm_position
    peak = 0.
    for _ in range(100):
        observation = plant.step(hold)
        peak = max(peak, float(np.max(abs(observation.arm_acceleration))))
    assert peak > model.profile.values("acceleration_rad_s2").max()
    # This is an expected failing baseline witness, not a dynamics pass.


def test_legacy_uniform_four_mm_rejects_floor_clearance_before_movement(model):
    legacy = copy.copy(model)
    raw = copy.deepcopy(model.profile.raw)
    del raw["chassis_floor_clearance_m"]
    legacy.profile = SimulationProfile(raw)
    plant = MujocoPlant(legacy)
    validator = CollisionValidator(legacy)
    initial = plant.observe()
    clear, margin, _ = validator.static_clearance(initial.qpos)
    assert not clear and margin < 0
    state = JointState.create(initial.arm_position)
    candidate = MotionGenerator(legacy.profile).propose(state, state.position + .001)
    certificate = validator.validate(candidate, initial.qpos)
    assert not certificate.accepted
    assert certificate.reason == "collision_enclosure"
    assert plant.revision == 0


def test_approved_clearance_changes_only_compiled_chassis_floor_pairs(model):
    legacy = copy.copy(model)
    raw = copy.deepcopy(model.profile.raw)
    del raw["chassis_floor_clearance_m"]
    legacy.profile = SimulationProfile(raw)
    old, current = CollisionValidator(legacy), CollisionValidator(model)
    np.testing.assert_array_equal(old.a, current.a)
    np.testing.assert_array_equal(old.b, current.b)
    m = model.mj
    floor, chassis = m.geom("floor").id, m.body("base_link").id
    selected = ((current.a == floor) & (m.geom_bodyid[current.b] == chassis)) | ((current.b == floor) & (m.geom_bodyid[current.a] == chassis))
    assert np.any(selected)
    np.testing.assert_array_equal(old.clearances[selected], np.full(np.sum(selected), .004))
    np.testing.assert_array_equal(current.clearances[selected], np.full(np.sum(selected), .0003))
    np.testing.assert_array_equal(current.clearances[~selected], old.clearances[~selected])
    assert current.static_clearance(MujocoPlant(model).observe().qpos)[0]


def clearance_scope_model(floor_kind="plane", floor_name="floor"):
    bodies = ''.join(f'<body pos="{i+2} 0 1"><joint name="j{i}"/><geom name="arm_geom{i}" type="sphere" size=".01"/></body>' for i in range(14))
    xml = (f'<mujoco><worldbody><geom name="{floor_name}" type="{floor_kind}" size="1 1 .1"/>'
           '<geom name="other_plane" type="plane" pos="0 0 -2" size="1 1 .1"/>'
           '<geom name="world_obstacle" type="box" pos="1 1 0" size=".1 .1 .1"/>'
           '<body name="base_link" pos="0 0 .1"><freejoint/><geom name="chassis" type="sphere" size=".01"/></body>'
           + bodies + '</worldbody></mujoco>')
    m = mujoco.MjModel.from_xml_string(xml)
    jids = np.array([m.joint(f"j{i}").id for i in range(14)])
    return SimpleNamespace(mj=m, profile=SimulationProfile.load(), arm_jids=jids,
        qpos_ids=m.jnt_qposadr[jids], dof_ids=m.jnt_dofadr[jids], identity="clearance-scope-fixture")


def test_chassis_exception_does_not_apply_to_other_world_geometry_or_arms():
    model = clearance_scope_model()
    validator = CollisionValidator(model)
    pairs = {frozenset((model.mj.geom(a).name, model.mj.geom(b).name)): clearance
             for a, b, clearance in zip(validator.a, validator.b, validator.clearances)}
    assert pairs[frozenset(("chassis", "floor"))] == .0003
    assert pairs[frozenset(("chassis", "other_plane"))] == .004
    assert pairs[frozenset(("chassis", "world_obstacle"))] == .004
    assert pairs[frozenset(("arm_geom0", "floor"))] == .004


@pytest.mark.parametrize("kind,name", [("box", "floor"), ("plane", "renamed_floor")])
def test_chassis_policy_refuses_missing_or_nonplane_named_floor(kind, name):
    with pytest.raises(ValueError, match="named world floor plane"):
        CollisionValidator(clearance_scope_model(kind, name))


def adversarial_model():
    profile = SimulationProfile.load()
    raw = copy.deepcopy(profile.raw)
    raw["max_candidate_s"] = 2.
    profile = SimulationProfile(raw)
    bodies = []
    for i in range(14):
        geom = '<geom type="capsule" fromto="0 0 0 1 0 0" size=".002"/>' if i == 0 else '<geom type="sphere" size=".002"/>'
        pos = "0 0 0" if i == 0 else f"{3 * i} 3 0"
        bodies.append(f'<body pos="{pos}"><joint name="j{i}"/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>{geom}</body>')
    xml = '<mujoco><worldbody><geom name="between_samples_obstacle" type="sphere" pos=".8 0 0" size=".002"/>' + ''.join(bodies) + '</worldbody></mujoco>'
    m = mujoco.MjModel.from_xml_string(xml)
    jids = np.array([m.joint(f"j{i}").id for i in range(14)])
    return SimpleNamespace(mj=m, profile=profile, arm_jids=jids, qpos_ids=m.jnt_qposadr[jids], dof_ids=m.jnt_dofadr[jids], identity="adversarial-capsule-v1")


@pytest.mark.parametrize("native", [False, True])
def test_swept_interior_collision_cannot_hide_between_clear_endpoints(native):
    model = adversarial_model()
    q = np.zeros(14)
    q[0], q[3], q[10] = -.03, -1., 1.
    target = q.copy()
    target[0] = .03
    path = MotionGenerator(model.profile).propose(JointState.create(q), target).export()
    validator = CollisionValidator(model, native=native)
    assert validator.static_clearance(q)[0]
    assert validator.static_clearance(target)[0]
    certificate = validator.validate(path, q, horizon_s=path.duration)
    assert not certificate.accepted and certificate.reason == "collision_enclosure"
    assert certificate.intervals == 1  # Never accept time-local refinements.


def test_short_clear_path_certificate_and_scene_drift():
    model = adversarial_model()
    q = np.zeros(14)
    q[0], q[3], q[10] = -.3, -1., 1.
    target = q.copy()
    target[0] += .001
    path = MotionGenerator(model.profile).propose(JointState.create(q), target).export()
    certificate = CollisionValidator(model).validate(path, q)
    assert certificate.accepted
    assert certificate.intervals > 0 and certificate.elapsed_ns > 0


def test_validator_rejects_overspeed_acceleration_jerk_and_arbitrary_function():
    model = adversarial_model()
    validator = CollisionValidator(model)
    q = np.zeros(14)
    q[0], q[3], q[10] = -.3, -1., 1.
    for v, a, j in [(1., 0., 0.), (0., 2., 0.), (0., 0., 20.)]:
        axes = tuple((PolynomialPhase(.1, float(pos), v if i == 0 else 0., a if i == 0 else 0., j if i == 0 else 0.),) for i, pos in enumerate(q))
        certificate = validator.validate(PolynomialTrajectory(.1, axes), q)
        assert not certificate.accepted and certificate.reason == "reference_derivative_limit"
    with pytest.raises(ValueError, match="polynomial"):
        validator.validate(SimpleNamespace(duration=.1, sample=lambda _: JointState.create(q)), q)


def test_polynomial_extrema_detect_peak_between_endpoints():
    # v(t)=.1 + t - t^2 peaks at .35 at t=.5; both endpoint values=.1.
    path = PolynomialTrajectory(1., ((PolynomialPhase(1., 0., .1, 1., -2.),),))
    _, _, velocity, acceleration, jerk = path.extrema()
    assert velocity[0] == pytest.approx(.35)
    assert acceleration[0] == pytest.approx(1.)
    assert jerk[0] == pytest.approx(2.)


def test_independent_early_stop_is_outside_time_local_box_union():
    from teleop_v2.motion import BrakeTrajectory, brake_bounds
    # Synthetic counterexample to the subdivision proof, not a selected-model
    # workload: a 10 microradian tracking budget isolates the geometric issue.
    profile = SimulationProfile.load()
    q = MujocoPlant().observe().arm_position
    velocity = np.zeros(14)
    velocity[[0,7]] = .005
    ordinary = PolynomialTrajectory(.2, tuple((PolynomialPhase(.2,float(p),float(v),0.,0.),) for p,v in zip(q,velocity)))
    stopped = BrakeTrajectory(JointState.create(q,velocity),profile).sample(1.).position
    mixed = ordinary.sample(.2).position
    mixed[0] = stopped[0]  # Left stopped at t0; right continued to t200ms.
    boxes = []
    for start in np.arange(0.,.2,.01):
        end = min(.2,start+.01)
        low,high,v,a,_ = ordinary.extrema(start,end)
        travel = brake_bounds(v,a,profile.values('acceleration_rad_s2'),profile.reference_jerk)[1]
        boxes.append((low-travel-1e-5,high+travel+1e-5))
    assert not any(np.all(mixed >= low) and np.all(mixed <= high) for low,high in boxes)
    low,high,v,a,_ = ordinary.extrema()
    travel = brake_bounds(v,a,profile.values('acceleration_rad_s2'),profile.reference_jerk)[1]
    assert np.all(mixed >= low-travel-1e-5) and np.all(mixed <= high+travel+1e-5)


def test_native_batch_exact_distance_parity_and_invalid_arguments(model):
    from teleop_v2.distance_batch import NativeDistanceBatch
    native = NativeDistanceBatch()
    validator = CollisionValidator(model, native=False)
    data = mujoco.MjData(model.mj)
    origin = MujocoPlant(model).observe().qpos
    rng = np.random.default_rng(18016)
    for _ in range(8):
        data.qpos[:] = origin
        data.qpos[model.qpos_ids] += rng.uniform(-.3, .3, 14)
        mujoco.mj_kinematics(model.mj, data)
        indices = rng.choice(len(validator.a), 80, replace=False)
        first, second = validator.a[indices], validator.b[indices]
        distances = np.array([mujoco.mj_geomDistance(model.mj, data, int(a), int(b), 100., None) for a, b in zip(first, second)])
        positive = distances > .00002
        first, second, distances = first[positive], second[positive], distances[positive]
        assert len(first) > 0
        assert native.check(model.mj, data, first, second, distances - .00001)[0]
        zeros = np.zeros(len(first))
        levers = np.zeros((len(first), 14))
        assert native.enclosure(model.mj, data, first, second, distances - .00001, zeros, levers, np.zeros(14))[0]
        # Every near-threshold pair must reach the narrow phase independently;
        # one early failure may not conceal a later broad-phase false negative.
        for index in range(len(first)):
            assert not native.enclosure(model.mj, data, first[index:index+1], second[index:index+1], distances[index:index+1] + .00001, zeros[:1], levers[:1], np.zeros(14))[0]
        for index in (0, len(first) // 2, len(first) - 1):
            threshold = distances - .00001
            threshold[index] += .00002
            clear, margin = native.check(model.mj, data, first, second, threshold)
            assert not clear and margin == pytest.approx(-.00001, abs=1e-10)
    with pytest.raises(ValueError, match="native"):
        native.check(model.mj, data, np.array([0]), np.array([1]), np.array([np.nan]))


def test_native_full_enclosure_matches_python_saved_and_random_scenes(model):
    import json
    from pathlib import Path
    raw = copy.deepcopy(model.profile.raw)
    raw["qualification"] = "NONCONFORMING_DIAGNOSTIC"
    raw["pair_clearance_overrides_m"] = {"base_link/world": .0003}
    diagnostic = RobotModel(profile=SimulationProfile(raw))
    native, oracle = CollisionValidator(diagnostic), CollisionValidator(diagnostic, native=False)
    rng = np.random.default_rng(4467)
    origin = MujocoPlant(diagnostic).observe().qpos
    outcomes = []
    for _ in range(25):
        qpos = origin.copy()
        qpos[diagnostic.qpos_ids] += rng.uniform(-.06, .06, 14)
        radius = rng.uniform(0., .002, 14)
        a, b = (validator._clearance(qpos, qpos[diagnostic.qpos_ids], radius) for validator in (native, oracle))
        assert a[0] == b[0]
        outcomes.append(a[0])
    source = Path('/home/alessandro/robot-dog/feather-teleop/runtime/collision-surfaces-final-verified.json')
    for row in json.loads(source.read_text())["rows"]:
        qpos = np.array(row["qpos"])
        a, b = native.static_clearance(qpos), oracle.static_clearance(qpos)
        assert a[0] == b[0] == False
        outcomes.append(a[0])
    assert any(outcomes) and not all(outcomes)
    path = MotionGenerator(diagnostic.profile).propose(JointState.create(origin[diagnostic.qpos_ids]), origin[diagnostic.qpos_ids]+.001)
    certificate = native.validate(path, origin, deadline_ns=0)
    assert not certificate.accepted and certificate.reason == "validation_deadline" and certificate.queries == 0


def test_only_proven_axisymmetric_wheel_rotation_is_geometry_invariant(model):
    validator = CollisionValidator(model)
    assert {model.mj.joint(j).name for j in validator.invariant_rotation_joints} == {'BpR','BpL','BpC'}
    qpos = MujocoPlant(model).observe().qpos
    certificate = PathCertificate(True,'fixture',1,1,.001,.2,model.identity,qpos,1)
    changed = qpos.copy()
    for name in ('BpR','BpL','BpC'):
        changed[model.mj.joint(name).qposadr[0]] += 3.7
    assert validator.drift_valid(certificate,changed,qpos[model.qpos_ids])
    changed[model.mj.joint('BwL').qposadr[0]] += .001
    assert not validator.drift_valid(certificate,changed,qpos[model.qpos_ids])
    first,second=mujoco.MjData(model.mj),mujoco.MjData(model.mj)
    first.qpos[:],second.qpos[:]=qpos,changed
    second.qpos[model.mj.joint('BwL').qposadr[0]]=qpos[model.mj.joint('BwL').qposadr[0]]
    mujoco.mj_kinematics(model.mj,first)
    mujoco.mj_kinematics(model.mj,second)
    wheels={int(model.mj.jnt_bodyid[j]) for j in validator.invariant_rotation_joints}
    for a,b in zip(validator.a,validator.b):
        if model.mj.geom_bodyid[a] not in wheels and model.mj.geom_bodyid[b] not in wheels: continue
        d1=mujoco.mj_geomDistance(model.mj,first,int(a),int(b),10.,None)
        d2=mujoco.mj_geomDistance(model.mj,second,int(a),int(b),10.,None)
        assert d1 == pytest.approx(d2,abs=1e-8)
    altered=RobotModel()
    body=int(altered.mj.jnt_bodyid[altered.mj.joint('BpL').id])
    geom=next(g for g in range(altered.mj.ngeom) if altered.mj.geom_bodyid[g]==body and altered.mj.geom_contype[g])
    altered.mj.geom_pos[geom,0] += .001
    assert altered.mj.joint('BpL').id not in CollisionValidator(altered).invariant_rotation_joints
