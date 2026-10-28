"""Finite native candidates and a deterministic, independent jerk-limited brake."""
from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np
from ruckig import InputParameter, Result, Ruckig, RuckigError, Trajectory

from .model import finite_vector


@dataclass(frozen=True)
class JointState:
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray

    @classmethod
    def create(cls, position, velocity=None, acceleration=None):
        n = len(position)
        return cls(finite_vector(position, n), finite_vector(np.zeros(n) if velocity is None else velocity, n), finite_vector(np.zeros(n) if acceleration is None else acceleration, n))


class NativeTrajectory:
    def __init__(self, native):
        self.native = native
        self.duration = float(native.duration)
        if not math.isfinite(self.duration) or self.duration < 0:
            raise ValueError("Invalid native trajectory duration")

    def sample(self, elapsed):
        if not math.isfinite(elapsed):
            raise ValueError("Invalid trajectory time")
        return JointState.create(*self.native.at_time(min(self.duration, max(0., elapsed))))

    def export(self):
        """Copy native phase coefficients into a picklable immutable path.

        Only a single target section is supported. Ruckig's optional cloud
        intermediate-waypoint path is never used by this local adapter.
        """
        profiles = self.native.profiles
        if len(profiles) != 1:
            raise ValueError("Unsupported multi-section native trajectory")
        axes = []
        for profile in profiles[0]:
            phases = []
            if profile.brake.duration > 0:
                for i, duration in enumerate(profile.brake.t):
                    if duration > 0:
                        phases.append(PolynomialPhase(duration, profile.brake.p[i], profile.brake.v[i], profile.brake.a[i], profile.brake.j[i]))
            for i, duration in enumerate(profile.t):
                if duration > 0:
                    phases.append(PolynomialPhase(duration, profile.p[i], profile.v[i], profile.a[i], profile.j[i]))
            remaining = self.duration - sum(p.duration for p in phases)
            if remaining > 1e-12 or not phases:
                phases.append(PolynomialPhase(max(0., remaining), profile.p[-1], profile.v[-1], profile.a[-1], 0.))
            axes.append(tuple(phases))
        return PolynomialTrajectory(self.duration, tuple(axes))


@dataclass(frozen=True)
class PolynomialPhase:
    duration: float
    position: float
    velocity: float
    acceleration: float
    jerk: float

    def sample(self, elapsed):
        t = min(self.duration, max(0., elapsed))
        return (self.position + self.velocity * t + self.acceleration * t * t / 2 + self.jerk * t ** 3 / 6,
                self.velocity + self.acceleration * t + self.jerk * t * t / 2,
                self.acceleration + self.jerk * t)


@dataclass(frozen=True)
class PolynomialTrajectory:
    duration: float
    axes: tuple[tuple[PolynomialPhase, ...], ...]

    def __post_init__(self):
        if not math.isfinite(self.duration) or self.duration < 0 or not self.axes:
            raise ValueError("Invalid polynomial duration")
        if not isinstance(self.axes, tuple) or any(not isinstance(axis, tuple) for axis in self.axes):
            raise ValueError("Polynomial axes must be immutable tuples")
        for phases in self.axes:
            if not phases or len(phases) > 32 or abs(sum(p.duration for p in phases) - self.duration) > 1e-9:
                raise ValueError("Invalid polynomial phases")
            for i, phase in enumerate(phases):
                if not all(math.isfinite(x) for x in (phase.duration, phase.position, phase.velocity, phase.acceleration, phase.jerk)) or phase.duration < 0:
                    raise ValueError("Nonfinite polynomial phase")
                if i and not all(abs(a-b) <= 1e-8 for a, b in zip(phases[i-1].sample(phases[i-1].duration), (phase.position, phase.velocity, phase.acceleration))):
                    raise ValueError("Discontinuous polynomial phase")

    def extrema(self, start=0., end=None, *, signed=False):
        """Exact polynomial extrema over an interval, not uniform samples.

        Return per-axis position lower/upper and absolute v/a/j maxima.
        Quadratic velocity roots bound position; linear acceleration roots
        bound velocity; acceleration extrema occur at phase endpoints.
        signed=True returns qlo/qhi/vlo/vhi/alo/ahi/absolute-j instead.
        """
        end = self.duration if end is None else end
        if not math.isfinite(start) or not math.isfinite(end) or not 0 <= start <= end <= self.duration + 1e-10:
            raise ValueError("Invalid extrema interval")
        values = []
        for phases in self.axes:
            offset = 0.
            positions, velocities, accelerations, jerks = [], [], [], []
            for phase in phases:
                lo, hi = max(0., start - offset), min(phase.duration, end - offset)
                offset += phase.duration
                if lo > hi or hi < 0 or lo > phase.duration:
                    continue
                times = [lo, hi]
                if phase.jerk:
                    critical_velocity = -phase.acceleration / phase.jerk
                    if lo <= critical_velocity <= hi:
                        times.append(critical_velocity)
                    discriminant = phase.acceleration ** 2 - 2 * phase.jerk * phase.velocity
                    if discriminant >= 0:
                        for root in ((-phase.acceleration - math.sqrt(discriminant)) / phase.jerk, (-phase.acceleration + math.sqrt(discriminant)) / phase.jerk):
                            if lo <= root <= hi: times.append(root)
                elif phase.acceleration:
                    root = -phase.velocity / phase.acceleration
                    if lo <= root <= hi: times.append(root)
                for t in times:
                    p, v, a = phase.sample(t)
                    positions.append(p)
                    velocities.append(v)
                    accelerations.append(a)
                jerks.append(abs(phase.jerk))
            if signed:
                # Signed state rectangles avoid replacing a one-direction
                # deceleration with fictitious positive acceleration.
                values.append((min(positions),max(positions),min(velocities),max(velocities),
                    min(accelerations),max(accelerations),max(jerks)))
            else:
                values.append((min(positions),max(positions),max(map(abs,velocities)),
                    max(map(abs,accelerations)),max(jerks)))
        return tuple(np.array(values).T)

    def sample(self, elapsed):
        if not math.isfinite(elapsed):
            raise ValueError("Invalid polynomial time")
        values = []
        clamped = min(self.duration, max(0., elapsed))
        for phases in self.axes:
            remaining = clamped
            for phase in phases:
                if remaining < phase.duration:
                    break
                remaining -= phase.duration
            else:
                # Includes zero-duration paths and the clamped final endpoint.
                remaining = phase.duration
            values.append(phase.sample(remaining))
        # Each selected phase yields exactly three scalars. Check the fresh
        # matrix once, then retain independent owned arrays for each field.
        # This preserves overflow rejection without revalidating three shapes.
        matrix = np.array(values, dtype=float).T
        if not np.isfinite(matrix).all():
            raise ValueError("Invalid finite polynomial sample")
        return JointState(*(field.copy() for field in matrix))

    def to_dict(self):
        return {"schema": "constant-jerk-phases-v1", "duration": self.duration,
                "axes": [[[p.duration, p.position, p.velocity, p.acceleration, p.jerk] for p in axis] for axis in self.axes]}

    def slice(self, start, end=None):
        end = self.duration if end is None else end
        if not math.isfinite(start) or not math.isfinite(end) or not 0 <= start <= end <= self.duration + 1e-10:
            raise ValueError("Invalid polynomial slice")
        end = min(end, self.duration)
        axes = []
        for phases in self.axes:
            offset = 0.
            result = []
            for phase in phases:
                lo, hi = max(0., start - offset), min(phase.duration, end - offset)
                offset += phase.duration
                if hi > lo:
                    p, v, a = phase.sample(lo)
                    result.append(PolynomialPhase(hi - lo, p, v, a, phase.jerk))
            if not result:
                remaining = start
                for phase in phases:
                    p, v, a = phase.sample(remaining)
                    if remaining <= phase.duration: break
                    remaining -= phase.duration
                result.append(PolynomialPhase(0., p, v, a, 0.))
            axes.append(tuple(result))
        return PolynomialTrajectory(end - start, tuple(axes))

    def subset(self, indices):
        indices = tuple(indices)
        if not indices or len(set(indices)) != len(indices) or any(type(i) is not int or i < 0 or i >= len(self.axes) for i in indices):
            raise ValueError("Invalid polynomial axis subset")
        return PolynomialTrajectory(self.duration, tuple(self.axes[i] for i in indices))

    def pad_to(self, duration):
        if not math.isfinite(duration) or duration < self.duration:
            raise ValueError("Invalid polynomial padding")
        if duration == self.duration:
            return self
        final = self.sample(self.duration)
        if np.max(np.abs(final.velocity)) > 1e-9 or np.max(np.abs(final.acceleration)) > 1e-9:
            raise ValueError("Only rest endpoints may be padded")
        axes = tuple(axis + (PolynomialPhase(duration - self.duration, float(final.position[i]), 0., 0., 0.),) for i, axis in enumerate(self.axes))
        return PolynomialTrajectory(duration, axes)

    def then(self, following):
        if not isinstance(following, PolynomialTrajectory) or len(self.axes) != len(following.axes):
            raise ValueError("Incompatible polynomial concatenation")
        return PolynomialTrajectory(self.duration + following.duration, tuple(a + b for a, b in zip(self.axes, following.axes)))

    @classmethod
    def combine(cls, *paths):
        if not paths or any(not isinstance(p, cls) for p in paths):
            raise ValueError("Polynomial paths required")
        duration = max(p.duration for p in paths)
        axes = []
        for path in paths:
            if path.duration == duration:
                axes.extend(path.axes)
                continue
            final = path.sample(path.duration)
            if np.max(np.abs(final.velocity)) > 1e-9 or np.max(np.abs(final.acceleration)) > 1e-9:
                raise ValueError("Only rest endpoints may be padded")
            axes.extend(axis + (PolynomialPhase(duration - path.duration,
                float(final.position[i]), 0., 0., 0.),) for i, axis in enumerate(path.axes))
        # Validate the complete graph once. Constructing a padded trajectory
        # for every group first only repeated this same coefficient checking.
        return cls(duration, tuple(axes))

    @classmethod
    def from_dict(cls, value):
        if value.get("schema") != "constant-jerk-phases-v1":
            raise ValueError("Unknown polynomial schema")
        return cls(float(value["duration"]), tuple(tuple(PolynomialPhase(*map(float, p)) for p in axis) for axis in value["axes"]))


class MotionGenerator:
    """A solver rejection returns no candidate, never mutates an active path.

    Generation uses half the profile's velocity ceiling to reserve the worst
    initial-acceleration cancellation excursion for the independent brake.
    """
    def __init__(self, profile):
        self.profile = profile
        self.otg = Ruckig(len(profile.names))

    def propose(self, state, goal):
        n = len(self.profile.names)
        goal = finite_vector(goal, n, "joint goal")
        if np.any(goal < self.profile.lower) or np.any(goal > self.profile.upper):
            return None
        request = InputParameter(n)
        request.current_position = state.position.tolist()
        request.current_velocity = state.velocity.tolist()
        request.current_acceleration = state.acceleration.tolist()
        request.target_position = goal.tolist()
        request.target_velocity = [0.] * n
        request.target_acceleration = [0.] * n
        request.max_velocity = self.profile.reference_velocity.tolist()
        request.max_acceleration = self.profile.reference_acceleration.tolist()
        request.max_jerk = self.profile.reference_jerk.tolist()
        native = Trajectory(n)
        try:
            result = self.otg.calculate(request, native)
        except RuckigError:
            return None
        if result not in (Result.Working, Result.Finished):
            return None
        return NativeTrajectory(native)


def brake_bounds(velocity_abs, acceleration_abs, maximum_acceleration, maximum_jerk):
    """Analytic bound valid for every state within the supplied v/a box.

    First cancel current acceleration with maximum jerk. Then brake the
    resulting velocity with symmetric triangular/trapezoidal acceleration.
    Cancellation absolute travel is bounded by v*a/J+a^3/(3*J^2).
    The subsequent symmetric stop travels exactly half its initial velocity
    times stop duration. Both bounds increase with absolute initial v and a,
    so their sum encloses the whole box, including opposite signs and reversal.
    """
    v, a, cap, jerk = np.broadcast_arrays(velocity_abs, acceleration_abs, maximum_acceleration, maximum_jerk)
    if not np.isfinite(np.r_[v.ravel(), a.ravel(), cap.ravel(), jerk.ravel()]).all() or np.any(v < 0) or np.any(a < 0) or np.any(cap <= 0) or np.any(jerk <= 0):
        raise ValueError("Invalid brake bound")
    peak = v + a * a / (2 * jerk)
    triangular = peak <= cap * cap / jerk
    stopped = np.where(triangular, 2 * np.sqrt(peak / jerk), peak / cap + cap / jerk)
    duration = a / jerk + stopped
    cancellation_travel = v*a/jerk + a**3/(3*jerk**2)
    return duration, cancellation_travel + .5*peak*stopped, peak


class BrakeTrajectory:
    """No solver, network, disk or allocation-heavy work at execution time.

    Each joint has up to four constant-jerk phases; a stopped joint holds.
    The policy and its any-interruption enclosure use the same analytic law.
    """
    def __init__(self, state, profile, *, enforce_envelope=True):
        self.initial = JointState.create(state.position, state.velocity, state.acceleration)
        self.profile = profile
        n = len(profile.names)
        if len(state.position) != n:
            raise ValueError("Brake state dimension")
        caps = profile.reference_acceleration
        jerks = profile.reference_jerk
        if type(enforce_envelope)is not bool:raise ValueError("explicit_brake_envelope_policy_required")
        self.envelope_time = self.envelope_travel = None
        if enforce_envelope:
            duration, travel, peak = brake_bounds(np.abs(state.velocity), np.abs(state.acceleration), caps, jerks)
            if np.any(np.abs(state.acceleration) > caps + 1e-10) or np.any(peak > profile.motion_velocity + 1e-10):
                raise ValueError("State has no profile-compliant brake reserve")
            if np.any(duration > profile.max_brake_time) or np.any(travel > profile.max_brake_travel):
                raise ValueError("Brake exceeds declared envelope")
            self.envelope_time = duration
            self.envelope_travel = travel
        self.phases = []
        for v, a, maximum_a, jerk in zip(state.velocity, state.acceleration, caps, jerks):
            phases = []
            if a:
                cancel = abs(a) / jerk
                phases.append((cancel, -math.copysign(jerk, a)))
                v += .5 * a * cancel
            if abs(v) > 1e-15:
                sign = math.copysign(1., v)
                ramp = min(math.sqrt(abs(v) / jerk), maximum_a / jerk)
                plateau = max(0., abs(v) / maximum_a - ramp)
                phases.append((ramp, -sign * jerk))
                if plateau:
                    phases.append((plateau, 0.))
                phases.append((ramp, sign * jerk))
            self.phases.append(tuple(phases))
        self.durations = np.array([sum(t for t, _ in p) for p in self.phases])
        self.duration = float(max(self.durations, default=0.))

    def sample(self, elapsed):
        if not math.isfinite(elapsed):
            raise ValueError("Invalid brake time")
        fields = (self.initial.position, self.initial.velocity, self.initial.acceleration)
        if any(type(value) is not np.ndarray or value.dtype != np.float64 or value.ndim != 1 for value in fields):
            return self._sample_array(elapsed)
        # Read the current fields each time; no cached state can outlive a
        # mutation. Local binary64 arithmetic avoids repeated NumPy indexing.
        p, v, a = (value.tolist() for value in fields)
        for index, phases in enumerate(self.phases):
            position, velocity, acceleration = p[index], v[index], a[index]
            remaining = max(0., elapsed)
            for duration, jerk in phases:
                if type(duration) not in (float, np.float64) or type(jerk) not in (float, np.float64):
                    return self._sample_array(elapsed)
                dt = min(remaining, float(duration))
                jerk = float(jerk)
                position += velocity*dt + acceleration*dt*dt/2 + jerk*dt**3/6
                velocity += acceleration*dt + jerk*dt*dt/2
                acceleration += jerk*dt
                remaining -= dt
                if remaining <= 0:
                    break
            p[index] = position
            v[index] = 0. if elapsed >= self.durations[index] else velocity
            a[index] = 0. if elapsed >= self.durations[index] else acceleration
        return JointState.create(p, v, a)

    def _sample_array(self, elapsed):
        """Preserve array-dtype arithmetic for noncanonical mutated fields."""
        p = self.initial.position.copy()
        v = self.initial.velocity.copy()
        a = self.initial.acceleration.copy()
        for index, phases in enumerate(self.phases):
            remaining = max(0., elapsed)
            for duration, jerk in phases:
                dt = min(remaining, duration)
                p[index] += v[index] * dt + a[index] * dt * dt / 2 + jerk * dt ** 3 / 6
                v[index] += a[index] * dt + jerk * dt * dt / 2
                a[index] += jerk * dt
                remaining -= dt
                if remaining <= 0:
                    break
            if elapsed >= self.durations[index]:
                v[index] = 0.
                a[index] = 0.
        return JointState.create(p, v, a)

    def export(self):
        axes = []
        for index, phases in enumerate(self.phases):
            position = float(self.initial.position[index])
            velocity = float(self.initial.velocity[index])
            acceleration = float(self.initial.acceleration[index])
            result = []
            for duration, jerk in phases:
                phase = PolynomialPhase(duration, position, velocity, acceleration, jerk)
                result.append(phase)
                position, velocity, acceleration = phase.sample(duration)
            remaining = self.duration - sum(p.duration for p in result)
            if remaining > 1e-12 or not result:
                result.append(PolynomialPhase(max(0., remaining), position, 0., 0., 0.))
            axes.append(tuple(result))
        return PolynomialTrajectory(self.duration, tuple(axes))


class ReferenceExecutor:
    """Local reference owner; authorization and collision proof are upstream."""
    def __init__(self, initial, profile):
        self.profile = profile
        self.state = JointState.create(initial)
        self.path = None
        self.elapsed = 0.
        self.mode = "hold"
        self.deadline_ns = 0
        self.pursuit_budget_ns = None

    def commit(self, path, deadline_ns, *, pursuit_budget_ns=None):
        if pursuit_budget_ns is not None and (type(pursuit_budget_ns) is not int or
                not 0 < pursuit_budget_ns <= math.floor(self.profile.raw['max_candidate_s']*1e9)):
            raise ValueError('Invalid proved pursuit progress budget')
        start = path.sample(0)
        if any(a.shape != b.shape or not bool(np.all(np.abs(a-b) <= 1e-9)) for a, b in zip((start.position, start.velocity, start.acceleration), (self.state.position, self.state.velocity, self.state.acceleration))):
            raise ValueError("Candidate reference origin drift")
        self.path = path
        self.elapsed = 0.
        self.mode = "pursuit"
        self.deadline_ns = deadline_ns
        self.pursuit_budget_ns = pursuit_budget_ns

    def state_at_future(self, dt):
        """Predict reference only; caller must also respect source expiry.

        Used for an explicitly scheduled activation tick. This does not predict
        measured plant state and never extends current motion authority.
        """
        if not math.isfinite(dt) or dt < 0:
            raise ValueError("Invalid prediction interval")
        if self.path is None:
            return JointState.create(self.state.position, self.state.velocity, self.state.acceleration)
        return self.path.sample(min(self.path.duration, self.elapsed + dt))

    def brake(self):
        if self.mode == "braking":
            return
        self.path = BrakeTrajectory(self.state, self.profile)
        self.elapsed = 0.
        self.mode = "braking"
        self.pursuit_budget_ns = None

    def authority_boundary(self, dt, now_ns):
        """Wall expiry and finite proved progress are separate constraints."""
        return self.mode == 'pursuit' and (now_ns >= self.deadline_ns or
            (self.pursuit_budget_ns is not None and self.pursuit_budget_ns < round(dt*1e9)))

    def advance(self, dt, now_ns):
        if not math.isfinite(dt) or dt < 0 or dt > self.profile.raw["executor_period_s"] + 1e-10:
            raise ValueError("Invalid executor step")
        if self.pursuit_budget_ns is not None and dt != self.profile.raw['physics_period_s']:
            raise ValueError('Proved pursuit progress requires the exact physics quantum')
        if self.authority_boundary(dt, now_ns):
            self.brake()
        if self.path is not None:
            if self.mode == 'pursuit' and self.pursuit_budget_ns is not None:
                self.pursuit_budget_ns -= round(dt*1e9)
            self.elapsed = min(self.elapsed + dt, self.path.duration)
            self.state = self.path.sample(self.elapsed)
            if self.elapsed >= self.path.duration:
                self.path = None
                self.mode = "hold"
                self.pursuit_budget_ns = None
        return self.state
