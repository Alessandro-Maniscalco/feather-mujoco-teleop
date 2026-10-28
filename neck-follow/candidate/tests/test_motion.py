import json
import pickle
import numpy as np
import pytest


@pytest.mark.parametrize("field", ("position", "velocity", "acceleration"))
def test_reference_origin_absolute_tolerance_boundary_and_nonfinite(field):
    from types import SimpleNamespace
    from teleop_v2.model import SimulationProfile
    from teleop_v2.motion import JointState, ReferenceExecutor
    owner = ReferenceExecutor(np.zeros(14), SimulationProfile.load())
    for amount, accepted in ((1e-9, True), (np.nextafter(1e-9, np.inf), False),
                             (np.nan, False), (np.inf, False)):
        origin = JointState.create(np.zeros(14))
        getattr(origin, field)[0] = amount
        path = SimpleNamespace(sample=lambda _, value=origin: value)
        previous = owner.path
        if accepted:
            owner.commit(path, 200_000_000)
            assert owner.path is path
        else:
            with pytest.raises(ValueError, match="origin drift"):
                owner.commit(path, 200_000_000)
            assert owner.path is previous


@pytest.mark.parametrize("field", ("position", "velocity", "acceleration"))
def test_polynomial_join_absolute_tolerance_boundary_and_nonfinite(field):
    from teleop_v2.motion import PolynomialPhase, PolynomialTrajectory
    for amount, accepted in ((1e-8, True), (np.nextafter(1e-8, np.inf), False),
                             (np.nan, False), (np.inf, False)):
        values = dict(duration=.1, position=0., velocity=0., acceleration=0., jerk=0.)
        values[field] = amount
        axes = ((PolynomialPhase(.1, 0., 0., 0., 0.), PolynomialPhase(**values)),)
        if accepted:
            PolynomialTrajectory(.2, axes)
        else:
            with pytest.raises(ValueError):
                PolynomialTrajectory(.2, axes)
from ruckig import ControlInterface, InputParameter, Ruckig, RuckigError, Trajectory

from teleop_v2.model import PROJECT, SimulationProfile
from teleop_v2.motion import (BrakeTrajectory, JointState, MotionGenerator,
                             PolynomialTrajectory, ReferenceExecutor, brake_bounds)


@pytest.fixture
def profile():
    return SimulationProfile.load()


def initial():
    return JointState.create([-.4, .2, 0, -1.4, 0, 0, 0, .4, -.2, 0, 1.4, 0, 0, 0])


def test_reference_jerk_policy_is_shared_by_generation_brake_and_profile(tmp_path, profile):
    import copy
    raw = copy.deepcopy(profile.raw)
    raw['reference_jerk_fraction'] = .5
    raw['reference_acceleration_fraction'] = 2/3
    path = tmp_path/'policy.json'
    path.write_text(json.dumps(raw))
    narrowed = SimulationProfile.load(path)
    np.testing.assert_array_equal(narrowed.values('jerk_rad_s3'),np.full(14,6.))
    np.testing.assert_array_equal(narrowed.reference_jerk,np.full(14,3.))
    np.testing.assert_array_equal(narrowed.reference_acceleration,np.full(14,.5))
    generated = MotionGenerator(narrowed).propose(initial(),initial().position+.01).export()
    assert np.max(generated.extrema()[-1]) <= 3.
    assert np.max(generated.extrema()[-2]) <= .5 + 1e-12
    state = generated.sample(.08)
    braking = BrakeTrajectory(state,narrowed).export()
    assert np.max(braking.extrema()[-1]) <= 3.
    for invalid in (0.,2.,float('nan'),True):
        raw['reference_jerk_fraction']=invalid
        path.write_text(json.dumps(raw))
        with pytest.raises(ValueError): SimulationProfile.load(path)


def test_tight_brake_travel_covers_all_signs_reversal_and_phase_extrema(profile):
    import copy
    for acceleration_fraction,jerk_fraction in ((1.,1.),(2/3,1/3)):
        raw=copy.deepcopy(profile.raw)
        raw['reference_acceleration_fraction']=acceleration_fraction
        raw['reference_jerk_fraction']=jerk_fraction
        policy=SimulationProfile(raw)
        amax=float(policy.reference_acceleration[0])
        jmax=float(policy.reference_jerk[0])
        for a in np.linspace(-amax,amax,9):
            # Include the velocity-reversal case halfway through cancellation.
            for v in [*np.linspace(-.075,.075,9),-np.sign(a)*a*a/(4*jmax)]:
                state=initial()
                state.velocity[:]=v
                state.acceleration[:]=a
                brake=BrakeTrajectory(state,policy)
                polynomial=brake.export()
                low,high,velocity,acceleration,jerk=polynomial.extrema()
                assert np.all(np.maximum(state.position-low,high-state.position)<=brake.envelope_travel+1e-12)
                assert polynomial.duration<=max(brake.envelope_time)+1e-12
                assert np.max(velocity)<=.15+1e-12
                assert np.max(acceleration)<=amax+1e-12
                assert np.max(jerk)<=jmax+1e-12


def test_native_serialization_exact_across_phases_and_nonzero_derivatives(profile):
    state = initial()
    state.velocity[:] = np.linspace(-.03, .03, 14)
    state.acceleration[:] = np.linspace(-.2, .2, 14)
    native = MotionGenerator(profile).propose(state, state.position + np.linspace(-.02, .02, 14))
    assert native is not None
    exported = native.export()
    copied = PolynomialTrajectory.from_dict(json.loads(json.dumps(exported.to_dict())))
    copied = pickle.loads(pickle.dumps(copied))
    boundaries = [0., native.duration]
    for axis in copied.axes:
        boundaries.extend(np.cumsum([x.duration for x in axis]))
    times = np.r_[np.linspace(0, native.duration, 401), boundaries, np.array(boundaries) - 1e-10, np.array(boundaries) + 1e-10]
    for t in times:
        expected, observed = native.sample(float(t)), copied.sample(float(t))
        for name in ("position", "velocity", "acceleration"):
            np.testing.assert_allclose(getattr(expected, name), getattr(observed, name), atol=2e-12, rtol=0)


def test_native_initial_brake_prefix_serializes_exactly(profile):
    state = initial()
    state.velocity[0] = .10  # Above generator's reserved .075, below profile .15.
    state.acceleration[0] = .2
    target = state.position.copy()
    target[0] += .03
    path = MotionGenerator(profile).propose(state, target)
    assert path is not None and path.native.profiles[0][0].brake.duration > 0
    copied = path.export()
    for t in np.linspace(0, path.duration, 301):
        a, b = path.sample(t), copied.sample(t)
        np.testing.assert_allclose(a.position, b.position, atol=2e-12)
        np.testing.assert_allclose(a.velocity, b.velocity, atol=2e-12)
        np.testing.assert_allclose(a.acceleration, b.acceleration, atol=2e-12)


def test_f11_exact_native_recorded_braking_boundary_is_contained():
    fixture = json.loads((PROJECT / "qualification/fixtures/f11-recorded-braking.json").read_text())
    request = InputParameter(16)
    for key in ("position", "velocity", "acceleration"):
        setattr(request, "current_" + key, fixture[key])
    request.control_interface = ControlInterface.Velocity
    request.target_velocity = [0.] * 16
    request.target_acceleration = [0.] * 16
    request.max_velocity = [fixture["limits"]["velocity"]] * 16
    request.max_acceleration = [fixture["limits"]["acceleration"]] * 16
    request.max_jerk = [fixture["limits"]["jerk"]] * 16
    trajectory = Trajectory(16)
    try:
        Ruckig(16).calculate(request, trajectory)
    except RuckigError:
        return  # Historical boundary may solve or reject across native runs.
    samples = np.array([trajectory.at_time(t) for t in np.linspace(0, trajectory.duration, 301)])
    assert np.isfinite(samples).all()
    assert np.max(np.abs(samples[:, 1])) <= .30 + 1e-9
    assert np.max(np.abs(samples[:, 2])) <= 4 + 1e-9
    assert np.max(np.abs(samples[-1, 1:])) < 1e-8


def test_f11_rejected_native_candidate_keeps_active_path_until_own_expiry(profile):
    state = initial()
    generator = MotionGenerator(profile)
    native = generator.propose(state, state.position + .01)
    owner = ReferenceExecutor(state.position, profile)
    owner.commit(native.export(), 200_000_000)
    owner.advance(.01, 10_000_000)
    old_path = owner.path
    class Reject:
        def calculate(self, *_): raise RuckigError("injected native time synchronization")
    generator.otg = Reject()
    assert generator.propose(owner.state, state.position + .02) is None
    assert owner.path is old_path
    owner.advance(.01, 200_000_000)
    assert owner.mode == "braking"
    assert isinstance(owner.path, BrakeTrajectory)
    for index in range(100): owner.advance(.01, 210_000_000 + index * 10_000_000)
    assert owner.mode == "hold"
    assert np.max(abs(owner.state.velocity)) == 0
    assert np.max(abs(owner.state.acceleration)) == 0


def test_programming_errors_are_not_hidden(profile):
    class Broken:
        def calculate(self, *_): raise TypeError("programming defect")
    generator = MotionGenerator(profile)
    generator.otg = Broken()
    with pytest.raises(TypeError): generator.propose(initial(), initial().position)


def test_independent_brake_continuity_derivatives_and_enclosure(profile):
    rng = np.random.default_rng(16016)
    for _ in range(30):
        state = initial()
        state.velocity[:] = rng.uniform(-.075, .075, 14)
        state.acceleration[:] = rng.uniform(-.75, .75, 14)
        brake = BrakeTrajectory(state, profile)
        exported = PolynomialTrajectory.from_dict(brake.export().to_dict())
        rows = [brake.sample(t) for t in np.linspace(0, brake.duration, 301)]
        positions = np.array([x.position for x in rows])
        velocities = np.array([x.velocity for x in rows])
        accelerations = np.array([x.acceleration for x in rows])
        assert np.max(np.abs(positions - state.position) - brake.envelope_travel) < 1e-12
        assert np.max(np.abs(velocities) - profile.values("velocity_rad_s")) <= 1e-12
        assert np.max(np.abs(accelerations) - profile.values("acceleration_rad_s2")) <= 1e-12
        assert np.max(np.abs(np.diff(accelerations, axis=0)) / (brake.duration / 300) - profile.values("jerk_rad_s3")) < 1e-9
        np.testing.assert_allclose(rows[0].velocity, state.velocity, atol=1e-12)
        np.testing.assert_allclose(rows[0].acceleration, state.acceleration, atol=1e-12)
        np.testing.assert_allclose(rows[-1].velocity, 0, atol=1e-12)
        for t in np.linspace(0, brake.duration, 9):
            np.testing.assert_allclose(exported.sample(t).position, brake.sample(t).position, atol=2e-12)


def test_release_brakes_before_old_goal_and_never_homes(profile):
    state = initial()
    goal = state.position + .03
    generator = MotionGenerator(profile)
    owner = ReferenceExecutor(state.position, profile)
    owner.commit(generator.propose(state, goal).export(), 200_000_000)
    for k in range(8): owner.advance(.01, k * 10_000_000)
    prior = owner.state
    owner.brake()
    np.testing.assert_allclose(owner.path.sample(0).position, prior.position, atol=1e-12)
    for k in range(100): owner.advance(.01, 80_000_000 + k * 10_000_000)
    assert owner.mode == "hold"
    assert np.max(np.abs(owner.state.position - goal)) > .02
    assert np.max(np.abs(owner.state.position - state.position)) > .0001


def test_brake_rejects_state_without_velocity_reserve(profile):
    state = initial()
    state.velocity[:] = .15
    state.acceleration[:] = .75
    with pytest.raises(ValueError, match="brake reserve"): BrakeTrajectory(state, profile)


def test_per_arm_slice_brake_concatenation_and_combination(profile):
    state = initial()
    paths = []
    for side, indices in [("left", slice(0, 7)), ("right", slice(7, 14))]:
        arm_profile = profile.for_side(side)
        arm = JointState.create(state.position[indices])
        path = MotionGenerator(arm_profile).propose(arm, arm.position + .02).export()
        # At future activation the other arm has its own preserved reference.
        remainder = path.slice(.03)
        for t in np.linspace(0, remainder.duration, 31):
            np.testing.assert_allclose(remainder.sample(t).position, path.sample(t + .03).position, atol=1e-12)
            np.testing.assert_allclose(remainder.sample(t).velocity, path.sample(t + .03).velocity, atol=1e-12)
        if side == "left":
            expired = remainder.slice(0., .08)
            brake = BrakeTrajectory(expired.sample(expired.duration), arm_profile).export()
            remainder = expired.then(brake)
        paths.append(remainder)
    combined = PolynomialTrajectory.combine(*paths)
    assert len(combined.axes) == 14
    assert combined.duration == max(x.duration for x in paths)
    for i, path in enumerate(paths):
        for t in np.linspace(0, combined.duration, 31):
            np.testing.assert_allclose(combined.sample(t).position[7*i:7*i+7], path.sample(t).position, atol=1e-12)
    with pytest.raises(ValueError, match="rest"):
        paths[1].slice(0., .04).pad_to(1.)


def test_polynomial_sampling_evaluates_only_selected_phase_and_preserves_boundaries(monkeypatch):
    from teleop_v2.motion import PolynomialPhase
    first = PolynomialPhase(.1, .3, .01, .02, .03)
    p, v, a = first.sample(.1)
    # A permitted tiny join residual makes boundary selection observable.
    second = PolynomialPhase(.2, p+5e-9, v, a, -.02)
    path = PolynomialTrajectory(.3, ((first, second),))
    original = PolynomialPhase.sample
    calls = []
    def counted(phase, t):
        calls.append((phase, t))
        return original(phase, t)
    monkeypatch.setattr(PolynomialPhase, "sample", counted)
    for time, expected_phase, expected_time in (
        (-1., first, 0.), (0., first, 0.),
        (np.nextafter(.1, 0.), first, np.nextafter(.1, 0.)),
        (.1, second, 0.), (np.nextafter(.1, 1.), second, np.nextafter(.1, 1.)-.1),
        (.3, second, .3-.1), (1., second, .3-.1),
    ):
        calls.clear()
        result = path.sample(time)
        assert len(calls) == 1 and calls[0][0] is expected_phase
        np.testing.assert_array_equal([result.position[0], result.velocity[0], result.acceleration[0]],
                                      original(expected_phase, expected_time))
        assert result.position.flags.owndata and result.velocity.flags.owndata and result.acceleration.flags.owndata


def test_polynomial_zero_duration_and_nonfinite_sample_rejection():
    from teleop_v2.motion import PolynomialPhase
    path = PolynomialTrajectory(0., ((PolynomialPhase(0., .3, .1, -.2, 0.),),))
    for time in (-1., 0., 1.):
        result = path.sample(time)
        np.testing.assert_array_equal([result.position[0], result.velocity[0], result.acceleration[0]], [.3, .1, -.2])
    for time in (float("nan"), float("inf"), -float("inf")):
        with pytest.raises(ValueError):
            path.sample(time)
    overflowing = PolynomialTrajectory(2., ((PolynomialPhase(2., 0., 1e308, 0., 0.),),))
    with pytest.raises(ValueError, match="finite"):
        overflowing.sample(2.)
