"""Single-owner MuJoCo executor with isolated per-arm planning.

No network, rendering, logger, native optimizer or collision query runs in step().
Candidates target an explicit future tick and retain their original input expiry.
This is a simulation candidate; a rejected profile cannot authorize movement.
"""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
import math
import pickle
import time
from types import SimpleNamespace

import numpy as np

from .domain import Candidate, MotionMode, Observation, SourceTime, Supervisor, INPUT_LIFETIME_NS,FORECAST_BRAKE_POLICY
from .mapping import quaternion_matrix
from .media import CaptureRegistry
from .model import RobotModel, SimulationProfile
from .motion import BrakeTrajectory, JointState, MotionGenerator, PolynomialPhase, PolynomialTrajectory, ReferenceExecutor
from .plant import MujocoPlant
from .polynomial_codec import MAGIC as POLYNOMIAL_MAGIC, decode_polynomial, encode_polynomial
from .workers import DeferredResult, Job, LatestWorker, _snapshot
from .source_history import SourceHistory, expiry as history_expiry, POLICY as HISTORY_POLICY, RELATIVE_CLOCK_POLICY, history_policy
from .history_codec import encode_history, estimate_packed as estimate_rate, CODEC_POLICY as HISTORY_CODEC_POLICY, codec_policy


CHANNELS = ("left", "right")
SLICES = {"left": slice(0, 7), "right": slice(7, 14)}
MOTION_POLICIES = ("position_target", "resolved_rate_regression_v1")
PLANNING_POLICIES = ("independent_latest", "serialized_fair_v1")
FAIR_POLICY = {"schema":"serialized_fair_v1", "maximum_preferred_wait_ns":20_000_000,
    "pending_limit":1, "retirement":"Existing final owner activation cutoff, independent of worker completion",
    "preference":"Alternate after accepted submission; no wait for an unauthorized preferred arm",
    "source":"Latest original unsubmitted Intent; no redating or backlog"}
PROGRESS_BUDGET_POLICY = 'source_and_simulation_budget_v2'
FRESH_RETRY_POLICY = 'one_fresh_if_peer_covered_v1'


def pursuit_remaining_s(executor, now_ns):
    """Authorized ordinary motion in a frozen reference, never a new lease.

    Whole physics quanta are the only reference progress the owner can consume.
    A fractional final quantum is unused and its brake begins at that boundary.
    """
    return pursuit_remaining_ns(executor,now_ns)/1e9


def pursuit_remaining_ns(executor, now_ns):
    remaining = max(0,executor.deadline_ns-now_ns)
    budget = getattr(executor,'pursuit_budget_ns',None)
    if budget is not None:
        quantum = round(executor.profile.raw['physics_period_s']*1e9)
        if executor.profile.raw.get('reference_transition_policy') == FORECAST_BRAKE_POLICY:
            # The owner brakes BEFORE a quantum whose projected end reaches
            # original expiry. Forecast that exact prefix, not a partial step.
            remaining = max(0,((remaining-1)//quantum)*quantum)
        remaining = min(remaining,(budget//quantum)*quantum)
    return remaining


def same_state(left, right):
    """Finite vectors at the unchanged absolute origin tolerance, no rtol."""
    return all(a.shape == b.shape and bool(np.all(np.abs(a-b) <= 1e-9)) for a,b in zip(
        (left.position,left.velocity,left.acceleration),
        (right.position,right.velocity,right.acceleration)))


def measured_summary(values, position, thresholds, lower, upper):
    """Exact small-vector checks without repeated NumPy reduction dispatch.

    Thresholds already include the unchanged1e-8 numerical allowance. NaN
    propagates to a field's peak exactly as np.max did, while every nonfinite
    value still fails the guard. Wrong dimensions also fail closed.
    """
    peaks, failures = {}, []
    for name, vector in values.items():
        if vector.ndim != 1:
            peaks[name] = math.nan
            failures.append(name)
            continue
        samples, limits = vector.tolist(), thresholds[name]
        bad = len(samples) != len(limits)
        peak, nan = 0., False
        for value, limit in zip(samples, limits):
            magnitude = abs(value)
            if math.isnan(magnitude):
                nan = True
            if not math.isfinite(magnitude) or magnitude > limit:
                bad = True
            if magnitude > peak:
                peak = magnitude
        peaks[name] = math.nan if nan else peak
        if bad:
            failures.append(name)
    samples = position.tolist() if position.ndim == 1 else []
    if len(samples) != len(lower) or any(not math.isfinite(value) or value < lo or value > hi
            for value,lo,hi in zip(samples,lower,upper)):
        failures.append("joint_reserve")
    return peaks, failures


def stationary_path(position):
    return PolynomialTrajectory(0., tuple((PolynomialPhase(0., float(p), 0., 0., 0.),) for p in position))


def future_path(executor, delay_s, now_ns):
    """Current authorized reference, then its deterministic brake and rest.

    The result is an immutable prediction, never an extension of authority.
    Prediction across a source deadline includes the brake at that deadline.
    """
    if executor.path is None:
        return stationary_path(executor.state.position)
    path = executor.path.export() if hasattr(executor.path, "export") else executor.path
    remaining = path.slice(executor.elapsed)
    if executor.mode == "pursuit":
        allowed = pursuit_remaining_s(executor,now_ns)
        if allowed < remaining.duration:
            remaining = remaining.slice(0., allowed)
            remaining = remaining.then(BrakeTrajectory(remaining.sample(remaining.duration), executor.profile).export())
    if delay_s >= remaining.duration:
        return stationary_path(remaining.sample(remaining.duration).position)
    return remaining.slice(delay_s)


def future_state(executor, delay_s, now_ns):
    """Sample the same finite forecast without rebuilding all its phases.

    Only the other arm needs a complete future path for collision proof. The
    candidate arm needs its origin, including a source-deadline brake if the
    activation falls after expiry. Commit still checks all fourteen joints.
    """
    if not math.isfinite(delay_s) or delay_s < 0:
        raise ValueError("Invalid reference prediction delay")
    if executor.path is None:
        return JointState.create(executor.state.position)
    path = executor.path
    remaining_s = max(0.,path.duration-executor.elapsed)
    if executor.mode == "pursuit":
        allowed_s = pursuit_remaining_s(executor,now_ns)
        if allowed_s < remaining_s and delay_s >= allowed_s:
            stop = BrakeTrajectory(path.sample(executor.elapsed+allowed_s),executor.profile)
            return stop.sample(delay_s-allowed_s)
    if delay_s >= remaining_s:
        return JointState.create(path.sample(path.duration).position)
    return path.sample(executor.elapsed+delay_s)


@dataclass(frozen=True)
class ReferenceContext:
    """Frozen internal state; forecasting happens exclusively in the worker.

    path_bytes comes from the already validated committed polynomial, never
    external input. A braking context holds the analytic brake's initial state
    so the worker can reconstruct it without an executor-side phase export.
    """
    mode: str
    state: JointState
    elapsed_s: float
    deadline_ns: int
    path_bytes: bytes | None
    brake_initial: JointState | None
    pursuit_budget_ns: int | None = None


def _context_executor(context,profile):
    """Reconstruct and validate one owned reference descriptor in the worker."""
    if type(context) is not ReferenceContext or context.mode not in ("hold","pursuit","braking"):
        raise ValueError("invalid_reference_context")
    if not math.isfinite(context.elapsed_s) or context.elapsed_s<0:
        raise ValueError("invalid_reference_elapsed")
    budget = getattr(context,'pursuit_budget_ns',None)
    if budget is not None and (type(budget) is not int or
            not 0 <= budget <= math.floor(profile.raw['max_candidate_s']*1e9) or context.mode != 'pursuit'):
        raise ValueError('invalid_reference_progress_budget')
    if (profile.raw.get('reference_horizon_policy') == PROGRESS_BUDGET_POLICY and
            context.mode == 'pursuit' and budget is None):
        raise ValueError('missing_reference_progress_budget')
    if context.mode=="hold":
        if context.path_bytes is not None or context.brake_initial is not None or not same_state(context.state,JointState.create(context.state.position)):
            raise ValueError("invalid_hold_context")
        path=None
    elif context.mode=="pursuit":
        if type(context.path_bytes) is not bytes or context.brake_initial is not None:
            raise ValueError("invalid_pursuit_context")
        path=(decode_polynomial(context.path_bytes) if context.path_bytes.startswith(POLYNOMIAL_MAGIC)
              else pickle.loads(context.path_bytes))  # Legacy owned archive snapshots; never wire pickle.
        if type(path) is not PolynomialTrajectory:
            raise ValueError("invalid_context_polynomial")
    else:
        if context.path_bytes is not None or type(context.brake_initial) is not JointState:
            raise ValueError("invalid_brake_context")
        path=BrakeTrajectory(context.brake_initial,profile)
    if path is not None and (context.elapsed_s>path.duration+1e-12 or not same_state(path.sample(context.elapsed_s),context.state)):
        raise ValueError("reference_context_state_drift")
    return SimpleNamespace(path=path,state=context.state,elapsed=context.elapsed_s,
                           deadline_ns=context.deadline_ns,mode=context.mode,profile=profile,
                           pursuit_budget_ns=budget)


def context_forecast(context,delay_s,submitted_ns,profile):
    """Complete other-arm authorized motion and brake, from submission time."""
    return future_path(_context_executor(context,profile),delay_s,submitted_ns)


def context_state(context,delay_s,submitted_ns,profile):
    """Candidate origin only, with identical descriptor validation and expiry."""
    return future_state(_context_executor(context,profile),delay_s,submitted_ns)


class _PlannerStages:
    def __init__(self, output, enabled):
        self.output,self.enabled=output,enabled
        output.clear()
        if enabled:
            self.wall,self.cpu=time.monotonic_ns(),time.thread_time_ns()

    def mark(self, name):
        if self.enabled:
            wall,cpu=time.monotonic_ns(),time.thread_time_ns()
            self.output[name]={"wall_ns":wall-self.wall,"thread_cpu_ns":cpu-self.cpu}
            self.wall,self.cpu=wall,cpu


def planning_factory(profile_path, channel, capture_stages=False, motion_policy="position_target"):
    """Worker owns IK, trajectory generation, private scene and full proof."""
    import pinocchio as pin
    from .model import ArmIK
    from .planner import CollisionValidator
    from .rate_policy import cartesian_rate, rate_path, policy_for_profile
    if motion_policy not in MOTION_POLICIES:
        raise ValueError("Unknown explicitly selected motion policy")
    profile = SimulationProfile.load(profile_path)
    task_rates=policy_for_profile(profile)
    rate_caps=dict(linear_cap_m_s=task_rates["linear_task_cap_m_s"],angular_cap_rad_s=task_rates["angular_task_cap_rad_s"])
    history_clock_rate=(profile.raw.get('source_clock_rate_bound_ppm')
        if profile.raw.get('source_history_clock_policy')==RELATIVE_CLOCK_POLICY else None)
    model = RobotModel(profile=profile)
    ik, validator = ArmIK(model), CollisionValidator(model)
    generator = MotionGenerator(profile.for_side(channel))
    side_profiles = {side:profile.for_side(side) for side in CHANNELS}
    index = SLICES[channel]
    stage_times = {}

    def compute(payload):
        stages = _PlannerStages(stage_times,capture_stages)
        # Neither construction nor brake prediction runs in the executor.
        # Use submission/activation times, never worker receipt time.
        other_channel="right" if channel=="left" else "left"
        origin=context_state(payload["references"][channel],payload["delay_s"],
                             payload["submitted_ns"],side_profiles[channel])
        other=context_forecast(payload["references"][other_channel],payload["delay_s"],
                               payload["submitted_ns"],side_profiles[other_channel])
        other_origin=other.sample(0.)
        stages.mark("reference_forecasts")
        goal = payload["goal"]
        transform = pin.SE3(quaternion_matrix(goal.orientation), np.asarray(goal.position))
        stages.mark("goal_transform")
        solved = ik.solve(payload["qpos"], {channel: transform}, active_sides=(channel,), deadline_ns=payload["deadline_ns"])
        stages.mark("ik")
        if not solved.converged:
            return {"accepted": False, "reason": "ik:" + solved.reason, "ik_ns": solved.elapsed_ns}
        estimate = None
        if motion_policy == "position_target":
            path = generator.propose(origin, solved.positions[index])
            stages.mark("native_generation")
            if path is None:
                return {"accepted": False, "reason": "native_generation_reject"}
            own = path.export()
        else:
            intent = payload["intent"]
            if intent.channel != channel or intent.goal != goal:
                return {"accepted":False, "reason":"rate_intent_mismatch"}
            estimate = (estimate_rate(payload['source_history'],intent,payload['submitted_ns'],**rate_caps) if history_clock_rate is None
                else estimate_rate(payload['source_history'],intent,payload['submitted_ns'],clock_rate_bound_ppm=history_clock_rate,**rate_caps))
            activation_ns = payload["submitted_ns"] + round(payload["delay_s"] * 1e9)
            horizon = min(profile.raw["max_candidate_s"], (history_expiry(intent)-activation_ns)/1e9)
            if payload["deadline_ns"] != activation_ns or payload["horizon_s"] != horizon:
                return {"accepted":False, "reason":"rate_original_horizon_mismatch"}
            origin_qpos = payload["qpos"].copy()
            origin_qpos[model.qpos_ids] = (np.concatenate((origin.position, other_origin.position))
                if channel == "left" else np.concatenate((other_origin.position, origin.position)))
            target = cartesian_rate(model, origin_qpos, channel, transform, estimate.linear, estimate.angular)
            stages.mark("history_and_resolved_rate")
            own = rate_path(generator, origin, target, horizon)
            stages.mark("native_generation")
            if own is None:
                return {"accepted":False, "reason":"native_rate_generation_reject"}
        stages.mark("polynomial_export")
        own_authorized = own
        if motion_policy == "position_target" and own.duration > payload["horizon_s"]:
            own_authorized = own.slice(0., payload["horizon_s"])
            own_authorized = own_authorized.then(BrakeTrajectory(own_authorized.sample(own_authorized.duration), side_profiles[channel]).export())
        stages.mark("authorized_brake_forecast")
        # Include every authorized pursuit and its complete stop on BOTH arms.
        # This geometric horizon never extends either source's pursuit grant.
        shared = PolynomialTrajectory.combine(own_authorized, other) if channel == "left" else PolynomialTrajectory.combine(other, own_authorized)
        stages.mark("shared_composition")
        certificate = validator.validate_scheduled(shared, payload["qpos"], deadline_ns=payload["deadline_ns"])
        stages.mark("shared_collision_proof")
        if not certificate.accepted or not math.isfinite(certificate.minimum_margin_m):
            return {"accepted": False, "reason": certificate.reason if not certificate.accepted else "nonfinite_certificate_margin",
                    "ik_ns": solved.elapsed_ns, "certificate_ns": certificate.elapsed_ns,
                    "certificate_horizon_s": certificate.horizon_s,
                    "minimum_margin_m": certificate.minimum_margin_m if math.isfinite(certificate.minimum_margin_m) else None}
        path_bytes = encode_polynomial(own)
        stages.mark("polynomial_encoding")
        return {"accepted": True, "reason": certificate.reason, "path_bytes": path_bytes,
                "certificate": certificate, "ik_ns": solved.elapsed_ns,
                "origin":origin,"other_origin":other_origin,"context_token":payload["context_token"],
                "rate_estimate":None if estimate is None else {"admitted":estimate.admitted,
                    "reason":estimate.reason,"samples":estimate.samples,"linear":estimate.linear,
                    "angular":estimate.angular,"expiry_ns":estimate.expiry_ns,"saturated":estimate.saturated}}
    compute.stage_times = stage_times
    return compute


@dataclass(frozen=True)
class ExpectedProgressBrake:
    path: object
    elapsed_s: float
    deadline_ns: int
    ordinary_ns: int
    remaining_ns: int
    submission_tick: int


@dataclass
class Pending:
    identity: str
    channel: str
    intent: object
    activation_tick: int
    activation_ns: int
    coupled_revision: int
    origin: JointState | None
    result: object = None
    pursuit_horizons: dict | None = None
    other_origin: JointState | None = None
    context_token: str | None = None
    admission_token: object = None
    fresh_retry: bool = False
    pursuit_budgets_ns: dict | None = None
    expected_progress_brakes: dict | None = None


class SimulationRuntime:
    """One caller owns all methods. External inputs arrive via bounded adapters.

    Startup only observes and holds the declared initial pose. Caller supplies
    authenticated session, actual presentation acknowledgments and deliberate
    acquisition. It must not label scripted acknowledgments as headset evidence.
    """
    neck=None
    def __init__(self, *, profile_path=None, initial_qpos=None, robot_id="carm03-mujoco-v2",
                 trace=None, workers=True, activation_lead_ticks=1, controller_mode="position_only",
                 worker_archive_dir=None, worker_archive_options=None, neck_preflight_reference=None,
                 motion_policy="position_target", planning_policy="independent_latest", worker_progress_channel=None,
                 source_clock_epoch="local-monotonic"):
        from pathlib import Path
        from .planner import CollisionValidator
        from .model import PROJECT
        if controller_mode not in ("position_only", "velocity_feedforward"):
            raise ValueError("Unknown explicitly selected controller mode")
        if motion_policy not in MOTION_POLICIES or planning_policy not in PLANNING_POLICIES:
            raise ValueError("Unknown explicitly selected motion/planning policy")
        if worker_progress_channel is not None and worker_progress_channel not in CHANNELS:
            raise ValueError("Unknown worker progress channel")
        from .owner_polynomial import load as load_owner_polynomial
        owner_polynomial = load_owner_polynomial()
        self._decode_owner_polynomial = owner_polynomial.decode
        self.owner_polynomial_backend = owner_polynomial.diagnostics()
        self.controller_mode = controller_mode
        self.motion_policy, self.planning_policy = motion_policy, planning_policy
        self._history_brake_markers = {side:None for side in CHANNELS}
        self._planning_preferred, self._planning_preference_until_ns = "left", 0
        self.profile_path = str(Path(profile_path or PROJECT / "profiles/simulation.json").resolve())
        self.profile = SimulationProfile.load(self.profile_path)
        from .timing_policy import BODY_TIMING_REVISIONS
        if self.profile.raw.get('owner_work_revision_sha256')in BODY_TIMING_REVISIONS:
            raise ValueError('complete_body_only_timing_revision_required')
        self.neck=None
        self.reference_horizon_policy = self.profile.raw.get('reference_horizon_policy','commit_wall_deadline_v1')
        self.reference_transition_policy = self.profile.raw.get('reference_transition_policy','invalidate_all_brakes_v1')
        self.source_lag_retry_policy = self.profile.raw.get('source_lag_retry_policy','alternate_v1')
        self._fresh_retry_channel = None
        self.candidate_commit_phase = self.profile.raw.get('candidate_commit_phase','next_cycle_v1')
        self.candidate_commit_offset_ns = round(self.profile.raw.get('candidate_commit_offset_s',0)*1e9)
        if self.candidate_commit_phase == 'end_of_submission_cycle_v1' and (
                planning_policy != 'serialized_fair_v1' or activation_lead_ticks != 1):
            raise ValueError('End-cycle admission requires serialized planning and exactly one predicted cycle')
        if self.source_lag_retry_policy == FRESH_RETRY_POLICY and (
                planning_policy != 'serialized_fair_v1' or activation_lead_ticks != 1):
            raise ValueError('Fresh source retry requires one-cycle serialized planning')
        if self.reference_transition_policy == FORECAST_BRAKE_POLICY and (
                planning_policy != 'serialized_fair_v1' or activation_lead_ticks != 1):
            raise ValueError('Forecast reference brake requires one-cycle serialized planning')
        self.history_clock_rate_bound_ppm=(self.profile.raw.get('source_clock_rate_bound_ppm')
            if self.profile.raw.get('source_history_clock_policy')==RELATIVE_CLOCK_POLICY else None)
        if self.history_clock_rate_bound_ppm is not None and motion_policy=='position_target':
            raise ValueError('Original-clock history requires the explicit resolved-rate motion policy')
        self.history_policy=history_policy(self.history_clock_rate_bound_ppm)
        self.history_codec_policy=codec_policy(self.history_clock_rate_bound_ppm)
        self._source_histories={side:(SourceHistory() if self.history_clock_rate_bound_ppm is None
            else SourceHistory(clock_rate_bound_ppm=self.history_clock_rate_bound_ppm)) for side in CHANNELS}
        from .domain import INFLIGHT_POLICIES
        admission_policy = self.profile.raw.get("candidate_admission_policy", "strict_latest")
        if admission_policy in INFLIGHT_POLICIES and planning_policy != "serialized_fair_v1":
            raise ValueError("Bounded in-flight approval requires serialized planning")
        self.model = RobotModel(profile=self.profile)
        self.plant = MujocoPlant(self.model, initial_qpos=initial_qpos)
        self.registry = CaptureRegistry()
        config = self.profile.raw
        if (motion_policy, planning_policy) != ("position_target", "independent_latest"):
            from .rate_policy import POLICY as RATE_POLICY
            config = {"profile":self.profile.raw,"motion_policy":motion_policy,"planning_policy":planning_policy,
                      "rate_policy":RATE_POLICY if motion_policy != "position_target" else None,
                      "history_policy":self.history_policy if motion_policy != "position_target" else None,
                      "history_codec":self.history_codec_policy if motion_policy != "position_target" else None,
                      "fair_policy":FAIR_POLICY if planning_policy != "independent_latest" else None}
        digest = hashlib.sha256(json.dumps(config, sort_keys=True).encode()).hexdigest()
        self.supervisor = Supervisor(robot_id=robot_id, config_hash=digest, model_hash=self.model.identity,
            source_clock_epoch=source_clock_epoch, plant_clock_epoch="local-monotonic", resolve_capture=self.registry.resolve,
            stationary_velocity=self.profile.raw["stationary_velocity_rad_s"],
            candidate_admission_policy=admission_policy,
            reference_transition_policy=self.reference_transition_policy,
            source_clock_rate_bound_ppm=self.profile.raw.get('source_clock_rate_bound_ppm'))
        self.references = {c: ReferenceExecutor(self.plant.observe().arm_position[SLICES[c]], self.profile.for_side(c)) for c in CHANNELS}
        self._reference_paths = {}
        self._cache_profile_limits()
        self.validator = CollisionValidator(self.model)
        self.preflight = self.validator.static_clearance(self.plant.observe().qpos)
        self.profile_admitted = bool(self.preflight[0])
        self.trace = trace
        self.period_ns = round(self.profile.raw["executor_period_s"] * 1e9)
        from .timing_policy import timing_limits
        self.timing_limits=timing_limits(self.profile.raw)
        self.owner_budget_ns=self.timing_limits['work_ns']
        self._last_owner_start_ns=None
        self.physics_dt = self.profile.raw["physics_period_s"]
        ratio = self.profile.raw["executor_period_s"] / self.physics_dt
        if abs(ratio - round(ratio)) > 1e-9 or activation_lead_ticks not in (1, 2, 3, 4):
            raise ValueError("Invalid finite executor schedule")
        self.physics_steps = round(ratio)
        self.lead = activation_lead_ticks
        self.tick_index = 0
        self.observation_sequence = 0
        self._guard_latched = set()
        self._last_physics_acceleration = None
        self._commit_preferred = "left"
        self.committed_sources = {c:None for c in CHANNELS}
        self.measured_peak = {name:0. for name in ("velocity", "acceleration", "jerk", "effort")}
        self._last_step_start_ns = None
        self._ever_authority = False
        self._startup_timing_blocked = False
        self._timing_healthy_since_ns = None
        self._non_timing_fault = False
        self.timing_ready = True
        self._request_wait_started = {c:None for c in CHANNELS}
        archive_options=dict(worker_archive_options or {})
        if self.profile.raw.get('planner_archive_policy')is not None:
            from .worker_archive import DISK_POLICY
            required=dict(storage_policy=DISK_POLICY,max_jobs=(1<<63)-1,max_bytes=512*1024**2,min_free_bytes=8*1024**3)
            if any(key in archive_options and archive_options[key]!=value for key,value in required.items()):
                raise ValueError('profile_bound_planner_archive_options_required')
            archive_options.update(required)
        self.workers = {c: LatestWorker(planning_factory, self.profile_path, c, worker_archive_dir is not None, motion_policy,
            name="teleop-v2-plan-"+c,
            archive_dir=None if worker_archive_dir is None else Path(worker_archive_dir)/c,
            archive_options=archive_options, progress_witness=c == worker_progress_channel) for c in CHANNELS} if workers and self.profile_admitted else {}
        self.pending = {}
        self.serial = 0
        self.last_submitted = {c: None for c in CHANNELS}
        self.certificate = None
        self.closed = False
        self.stats = {"commits": 0, "expired_results": 0, "rejected_results": 0, "missed_activation": 0,
                      "state_drift": 0, "jobs": 0, "max_step_ns": 0, "period_overruns": 0,"work_budget_overruns":0,
                      "trace_failures": 0, "guard_faults": 0,
                      "arm_commits": {c:0 for c in CHANNELS}, "max_request_wait_ns": {c:0 for c in CHANNELS},
                      "missed_ticks":0, "max_substep_ns":0, "stage_max_wall_ns":{}, "stage_max_thread_cpu_ns":{}}
        self.last_observation = self.plant.observe()
        if self.profile.raw.get('neck_following') is not None:
            from .head_follow import HeadCoordinator
            self.neck=HeadCoordinator(self,None if worker_archive_dir is None else Path(worker_archive_dir)/'head',archive_options=archive_options,preflight_reference=neck_preflight_reference)
        self._observe(self.last_observation.sample_ns)
        if not self.profile_admitted:
            self.supervisor.set_health(self.last_observation.sample_ns, healthy=False)
        self._record({"kind": "startup", "profile_admitted": self.profile_admitted,
                      "qualification": self.profile.raw.get("qualification", "experimental-baseline"),
                      "model_identity": self.model.identity, "preflight": self.preflight, "controller_mode":self.controller_mode,
                      "motion_policy":motion_policy,"planning_policy":planning_policy,
                      "owner_polynomial":self.owner_polynomial_backend,
                      "history_policy":self.history_policy if motion_policy != "position_target" else None,
                      "history_codec":self.history_codec_policy if motion_policy != "position_target" else None,
                      "fair_policy":FAIR_POLICY if planning_policy != "independent_latest" else None})

    def _cache_profile_limits(self):
        # This runtime binds one hashed profile for its entire lifetime. Cache
        # exactly those values, without rebuilding/deepcopying a side profile
        # during candidate admission or each 2 ms measured observation.
        self._limits = {name:self.profile.values(field) for name,field in (
            ("velocity","velocity_rad_s"),("acceleration","acceleration_rad_s2"),
            ("joint_effort","effort_nm"),("jerk","jerk_rad_s3"))}
        self._lower, self._upper = self.profile.lower, self.profile.upper
        for value in (*self._limits.values(),self._lower,self._upper):
            value.flags.writeable = False
        self._candidate_caps = {c:(tuple(self._limits["velocity"][SLICES[c]]),
                                  tuple(self._limits["acceleration"][SLICES[c]])) for c in CHANNELS}
        self._guard_thresholds = {name:tuple((value+1e-8).tolist()) for name,value in self._limits.items()}
        self._guard_lower, self._guard_upper = tuple(self._lower.tolist()), tuple(self._upper.tolist())

    def _record(self, event):
        if self.trace is not None:
            try:
                if self.trace.record(event) is False:
                    self.stats["trace_failures"] += 1
            except Exception:
                self.stats["trace_failures"] += 1

    def _fault(self, reason, event):
        """Bounded incident capture before changing control state."""
        if self.trace is None:
            self.stats["trace_failures"] += 1
            return
        try:
            if not self.trace.fault(reason, event, epoch=self.supervisor.session_epoch or "startup",
                                    material_identity=self.model.identity):
                self.stats["trace_failures"] += 1
        except Exception:
            self.stats["trace_failures"] += 1

    def external_fault(self, reason, now_ns, details=None):
        """Trusted local adapter failure permanently retracts runtime health.

        Capture the first external failure before changing authority. A fixed
        incident key bounds repeated reports, and logger failure cannot prevent
        braking or become a dependency of subsequent executor steps.
        """
        if type(reason) is not str or not 0 < len(reason) <= 256:
            raise ValueError("external_fault_reason")
        self._non_timing_fault = True
        if "external_health" not in self._guard_latched:
            self._guard_latched.add("external_health")
            self.stats["guard_faults"] += 1
            event = {"kind":"guard", "reason":"external_health", "cause":reason,
                "now_ns":now_ns,"details":details,
                "observed":None if self.last_observation is None else {
                    "sample_ns":self.last_observation.sample_ns,
                    "position":self.last_observation.arm_position.tolist(),
                    "velocity":self.last_observation.arm_velocity.tolist(),
                    "acceleration":self.last_observation.arm_acceleration.tolist(),
                    "effort":self.last_observation.arm_effort.tolist()},
                "reference":{c:{"mode":self.references[c].mode,
                    "position":self.references[c].state.position.tolist(),
                    "velocity":self.references[c].state.velocity.tolist(),
                    "acceleration":self.references[c].state.acceleration.tolist(),
                    "deadline_ns":self.references[c].deadline_ns} for c in CHANNELS},
                "committed_source_ns":{c:None if self.committed_sources[c] is None else self.committed_sources[c].original for c in CHANNELS}}
            self._fault("external_health",event)
            self._record(event)
        self.supervisor.set_health(now_ns,healthy=False)
        self._synchronize_brakes()

    def _observe(self, now_ns, observed=None):
        observed = self.plant.observe(now_ns) if observed is None else observed
        previous = self.last_observation
        # Re-reading an identical acquisition does not fabricate a new source
        # time. Changed state at the same source time is invalid evidence.
        if previous is not None and now_ns == previous.sample_ns and self.observation_sequence:
            if observed.revision == previous.revision:
                return previous
        self.last_observation = observed
        self.observation_sequence += 1
        timestamp = SourceTime("local-monotonic", now_ns, now_ns, now_ns + 1_000_000_000)
        for channel in CHANNELS:
            ix = SLICES[channel]
            self.supervisor.observe(Observation(channel, self.observation_sequence, (timestamp,)*3,
                tuple(observed.arm_position[ix]), tuple(observed.arm_velocity[ix]),
                tuple(observed.arm_effort[ix])), now_ns)
            if np.any(np.abs(observed.arm_acceleration[ix]) > self.profile.raw["stationary_acceleration_rad_s2"]):
                self.supervisor.invalidate_stationary(channel, self.observation_sequence, now_ns,
                                                     reason="measured_acceleration_not_stationary")
        return observed

    def _measured_guard(self, observed, now_ns):
        p = self.profile
        previous = self._last_physics_acceleration
        jerk = None
        if previous is not None and observed.simulation_time_s > previous[0]:
            jerk = (observed.arm_acceleration - previous[1]) / (observed.simulation_time_s - previous[0])
        self._last_physics_acceleration = (observed.simulation_time_s, observed.arm_acceleration.copy())
        values = {"velocity": observed.arm_velocity, "acceleration": observed.arm_acceleration,
                  "joint_effort": observed.arm_effort}
        limits = self._limits
        if jerk is not None:
            values["jerk"] = jerk
        peaks, failures = measured_summary(values,observed.arm_position,self._guard_thresholds,
                                          self._guard_lower,self._guard_upper)
        for name, peak in peaks.items():
            key = "effort" if name == "joint_effort" else name
            self.measured_peak[key] = max(self.measured_peak[key], peak)
        if not failures:
            return
        self._non_timing_fault = True
        new_failures = set(failures) - self._guard_latched
        if new_failures:
            self.stats["guard_faults"] += 1
            # Preserve the first pre-guard values for each cause. Finite named
            # causes bound log volume even during a persistent plant failure.
            event = {"kind": "guard", "reason": "measured_constraints", "failures": sorted(new_failures),
                "now_ns": now_ns, "physics_revision": observed.revision,
                "model_identity": self.model.identity, "profile_identity": p.raw["identity"],
                "observed": {"position_rad": observed.arm_position.tolist(), "velocity_rad_s": observed.arm_velocity.tolist(),
                    "acceleration_rad_s2": observed.arm_acceleration.tolist(), "effort_nm": observed.arm_effort.tolist(),
                    "jerk_rad_s3": None if jerk is None else jerk.tolist()},
                "limits": {name: limits[name].tolist() for name in limits},
                "reference": {c:{"position":self.references[c].state.position.tolist(),
                    "velocity":self.references[c].state.velocity.tolist(),
                    "acceleration":self.references[c].state.acceleration.tolist(),
                    "deadline_ns":self.references[c].deadline_ns,
                    "mode":self.references[c].mode} for c in CHANNELS},
                "source": {c:None if self.supervisor.channels[c].latest is None else {
                    "original_ns":self.supervisor.channels[c].latest.source.original,
                    "earliest_ns":self.supervisor.channels[c].latest.source.earliest_ns,
                    "sequence":self.supervisor.channels[c].latest.sequence} for c in CHANNELS}}
            self._fault("measured_constraints", event)
            self._record(event)
            self._guard_latched.update(new_failures)
        self.supervisor.set_health(now_ns, healthy=False)

    def _scene_guard(self, now_ns):
        if self.certificate is None:
            return
        shared = np.concatenate([self.references[c].state.position for c in CHANNELS])
        if self.validator.drift_valid(self.certificate, self.last_observation.qpos, shared):
            return
        self._non_timing_fault = True
        if "scene_or_tracking" not in self._guard_latched:
            self._guard_latched.add("scene_or_tracking")
            self.stats["guard_faults"] += 1
            event = {"kind": "guard", "reason": "measured_scene_or_tracking_drift", "now_ns": now_ns,
                "observed_sample_ns":self.last_observation.sample_ns,
                "measured_qpos":self.last_observation.qpos.tolist(), "reference":shared.tolist(),
                "observed_velocity":self.last_observation.arm_velocity.tolist(),
                "observed_acceleration":self.last_observation.arm_acceleration.tolist(),
                "observed_effort":self.last_observation.arm_effort.tolist(),
                "reference_velocity":np.concatenate([self.references[c].state.velocity for c in CHANNELS]).tolist(),
                "reference_acceleration":np.concatenate([self.references[c].state.acceleration for c in CHANNELS]).tolist(),
                "source":{c:None if self.supervisor.channels[c].latest is None else {
                    "original_ns":self.supervisor.channels[c].latest.source.original,
                    "sequence":self.supervisor.channels[c].latest.sequence} for c in CHANNELS}}
            self._fault("measured_scene_or_tracking_drift", event)
            self._record(event)
        self.supervisor.set_health(now_ns, healthy=False)

    def _synchronize_brakes(self):
        for channel in CHANNELS:
            state = self.supervisor.channels[channel]
            mode = state.mode
            if self.motion_policy != "position_target":
                marker = (state.generation, state.brake_started_ns)
                preserve=(getattr(self,'reference_transition_policy',None) == FORECAST_BRAKE_POLICY and
                          state.reason == 'forecast_reference_boundary')
                if state.latest is None or (mode == MotionMode.BRAKING and marker != self._history_brake_markers[channel]
                        and not preserve):
                    self._source_histories[channel].reset()
                if mode == MotionMode.BRAKING:
                    self._history_brake_markers[channel] = marker
            if mode != MotionMode.ACTIVE and self.references[channel].mode == "pursuit":
                self.references[channel].brake()

    def _poll(self):
        for channel, worker in self.workers.items():
            try:
                result = getattr(worker, "poll_deferred", worker.poll)()
            except (ValueError, TypeError, pickle.UnpicklingError, EOFError):
                # Do not advance the domain clock beyond the enclosing tick's
                # admission clock. Preserve the actual detection time too.
                self.external_fault("invalid_worker_result_envelope", self.supervisor._last_now_ns,
                                    details={"channel":channel,"detected_ns":time.monotonic_ns()})
                continue
            pending = self.pending.get(channel)
            if result is not None:
                matches = pending is not None and result.identity == pending.identity
                self._record({"kind":"plan_result_received", "channel":channel,"identity":result.identity,
                    "started_ns":result.started_ns,"finished_ns":result.finished_ns,
                    "deadline_ns":getattr(result,"deadline_ns",None),"polled_ns":time.monotonic_ns(),
                    "pending_identity":None if pending is None else pending.identity,
                    "input_source_ns":pending.intent.source.original if matches else None,
                    "disposition":"matched" if matches else "retired_or_superseded", "error":result.error})
                if matches:
                    pending.result = result

    def _track_request_wait(self, now_ns):
        for channel in CHANNELS:
            intent = self.supervisor.channels[channel].latest
            if intent is None or self.supervisor._intent_reason(intent, now_ns):
                self._request_wait_started[channel] = None
                continue
            if self._request_wait_started[channel] is None:
                self._request_wait_started[channel] = now_ns
            waited = now_ns - self._request_wait_started[channel]
            self.stats["max_request_wait_ns"][channel] = max(self.stats["max_request_wait_ns"][channel], waited)

    def _commit_due(self, now_ns, *, final=True, clock=None, end_of_cycle=False):
        self._track_request_wait(now_ns)
        # At cycle end all predicted physics advances have already happened.
        # The same descriptor/origin/proof checks apply; no worker wait or
        # source-time renewal is introduced by this earlier admission phase.
        commit_tick = self.tick_index + int(end_of_cycle)
        # Shared proofs conflict after one commit. Rotate only after a real
        # success; tick parity can resonate with input/planner cadence.
        preferred = self._commit_preferred
        order = (preferred, "right" if preferred == "left" else "left")
        for channel in order:
            if clock is not None:
                now_ns = clock()
            pending = self.pending.get(channel)
            if pending is None or pending.activation_tick > commit_tick:
                continue
            if (not final and pending.activation_tick == commit_tick and
                pending.result is None and now_ns < pending.activation_ns +
                    (self.period_ns if end_of_cycle else 0)):
                # One bounded repoll after existing owner work, before the
                # first physics advance. Do not discard a still-in-time
                # worker merely because this tick arrived early in wall time.
                continue
            del self.pending[channel]
            try:
                token = pending.admission_token
                if token is not None and (
                        token.identity != pending.identity or token.intent is not pending.intent or
                        token.activation_tick != pending.activation_tick or token.activation_ns != pending.activation_ns or
                        token.context_token != pending.context_token):
                    self.stats["rejected_results"] += 1
                    self._record({"kind":"plan_reject", "channel":channel,
                        "reason":"submitted_context_mismatch", "identity":pending.identity})
                    continue
                result = pending.result
                if pending.activation_tick < commit_tick or now_ns >= pending.activation_ns + self.period_ns or result is None:
                    self.stats["missed_activation"] += 1
                    self._record({"kind":"plan_reject", "channel":channel, "reason":"missed_activation", "identity":pending.identity,
                        "now_ns":now_ns, "activation_ns":pending.activation_ns, "activation_tick":pending.activation_tick,
                        "result_present":result is not None})
                    continue
                if result.error or result.finished_ns >= pending.activation_ns:
                    self.stats["expired_results"] += 1
                    self._record({"kind":"plan_reject", "channel":channel, "reason":result.error or "worker_deadline",
                        "identity":pending.identity, "started_ns":result.started_ns, "finished_ns":result.finished_ns,
                        "activation_ns":pending.activation_ns, "now_ns":now_ns})
                    continue
                intent = pending.intent
                if not self.supervisor.precheck_candidate(channel, intent.stamp, intent.sequence,
                        intent.source.earliest_ns + INPUT_LIFETIME_NS, pending.activation_ns + self.period_ns,
                        pending.coupled_revision, now_ns, submitted=pending.admission_token):
                    self.stats["rejected_results"] += 1
                    domain_reason = self.supervisor.events[-1].reason if self.supervisor.events else None
                    if (getattr(self,'source_lag_retry_policy','alternate_v1') == FRESH_RETRY_POLICY and
                            domain_reason == 'candidate_source_lag' and not pending.fresh_retry):
                        self._fresh_retry_channel = channel
                    self._record({"kind":"plan_reject", "channel":channel, "reason":"authority_commit_reject", "identity":pending.identity,
                        "domain_reason":domain_reason,
                        "candidate_sequence":intent.sequence, "latest_sequence":self.supervisor.channels[channel].last_sequence,
                        "candidate_coupled_revision":pending.coupled_revision, "coupled_revision":self.supervisor.coupled_revision})
                    continue
                if type(result) is DeferredResult:
                    try:
                        if result.deadline_ns != pending.activation_ns:
                            raise ValueError("result_deadline_mismatch")
                        result = result.materialize()
                    except (ValueError, TypeError, pickle.UnpicklingError, EOFError):
                        self.stats["rejected_results"] += 1
                        self.external_fault("invalid_worker_result_payload", now_ns,
                                            details={"channel":channel,"detected_ns":time.monotonic_ns()})
                        continue
                payload = result.payload
                if not payload["accepted"]:
                    self.stats["rejected_results"] += 1
                    self._record({"kind": "plan_reject", "channel": channel, "reason": payload["reason"],
                        "identity":pending.identity, "started_ns":result.started_ns, "finished_ns":result.finished_ns,
                        "activation_ns":pending.activation_ns, "now_ns":now_ns})
                    continue
                reference = self.references[channel]
                cached_path = payload.get("path_bytes")
                if cached_path is not None:
                    try:
                        if "path" in payload:
                            raise ValueError("ambiguous_result_path")
                        path = self._decode_owner_polynomial(cached_path)
                    except (ValueError, TypeError, OverflowError):
                        self.stats["rejected_results"] += 1
                        self._record({"kind":"plan_reject", "channel":channel,
                            "reason":"invalid_polynomial_coefficients", "identity":pending.identity})
                        continue
                else:
                    path = payload["path"]  # Controlled legacy component/archive fixtures.
                certificate = payload["certificate"]
                proof_kind = certificate.proof_kind
                max_horizon = self.profile.raw["max_candidate_s"] + (self.profile.raw["max_brake_s"] if proof_kind == "scheduled" else 0.)
                if (not certificate.accepted or certificate.model_identity != self.model.identity or
                    proof_kind not in ("ordinary", "scheduled") or
                    not math.isfinite(certificate.horizon_s) or certificate.horizon_s <= 0 or
                    certificate.horizon_s > max_horizon + 1e-12 or
                    (proof_kind == "scheduled" and pending.pursuit_horizons is None)):
                    self.stats["rejected_results"] += 1
                    self._record({"kind":"plan_reject", "channel":channel, "reason":"invalid_certificate_horizon_or_identity"})
                    continue
                start = path.sample(0.)
                if pending.context_token is not None and (
                    payload.get("context_token")!=pending.context_token or type(payload.get("origin")) is not JointState or
                    type(payload.get("other_origin")) is not JointState or not same_state(start,payload["origin"])):
                    self.stats["rejected_results"] += 1
                    self._record({"kind":"plan_reject","channel":channel,"reason":"reference_context_result_mismatch","identity":pending.identity})
                    continue
                if not same_state(start,reference.state):
                    self.stats["state_drift"] += 1
                    self._record({"kind":"plan_reject", "channel":channel, "reason":"origin_or_scene_drift", "identity":pending.identity})
                    continue
                other_channel = "right" if channel == "left" else "left"
                other_state = self.references[other_channel].state
                other_origin = payload["other_origin"] if pending.context_token is not None else pending.other_origin
                if other_origin is None or not same_state(other_origin,other_state):
                    self.stats["state_drift"] += 1
                    self._record({"kind":"plan_reject", "channel":channel, "reason":"other_arm_origin_drift", "identity":pending.identity})
                    continue
                shared_reference = np.concatenate([self.references[c].state.position for c in CHANNELS])
                if not self.validator.drift_valid(certificate, self.last_observation.qpos, shared_reference):
                    self.stats["state_drift"] += 1
                    self._record({"kind":"plan_reject", "channel":channel, "reason":"origin_or_scene_drift", "identity":pending.identity})
                    continue
                intent = pending.intent
                try:
                    if cached_path is None:
                        cached_path=_snapshot(path)
                except (ValueError,TypeError,OverflowError):
                    self.stats["rejected_results"] += 1
                    self._record({"kind":"plan_reject","channel":channel,"reason":"invalid_committed_reference_snapshot","identity":pending.identity})
                    continue
                if clock is not None:
                    now_ns = clock()
                horizons = pending.pursuit_horizons if proof_kind == "scheduled" else {c:certificate.horizon_s for c in CHANNELS}
                progress_budget = getattr(self,'reference_horizon_policy','commit_wall_deadline_v1') == PROGRESS_BUDGET_POLICY
                if progress_budget and (any(type(horizons.get(c)) not in (int,float) or
                        not math.isfinite(horizons[c]) or not 0 <= horizons[c] <= self.profile.raw['max_candidate_s']
                        for c in CHANNELS) or horizons[channel] <= 0):
                    self.stats['rejected_results'] += 1
                    self._record({'kind':'plan_reject','channel':channel,'reason':'invalid_reference_progress_horizon',
                                  'identity':pending.identity})
                    continue
                budgets = pending.pursuit_budgets_ns
                if progress_budget:
                    if budgets is None:  # Owned legacy component fixtures.
                        budgets = {c:math.floor(horizons[c]*1e9) for c in CHANNELS}
                    if (set(budgets) != set(CHANNELS) or any(type(budgets[c]) is not int or
                            not 0 <= budgets[c] <= math.floor(self.profile.raw['max_candidate_s']*1e9) or
                            abs(budgets[c]-horizons[c]*1e9) > 1e-6 for c in CHANNELS) or
                            budgets[channel] < 1 or any(c != channel and self.references[c].mode == 'pursuit' and
                            self.references[c].pursuit_budget_ns is None for c in CHANNELS)):
                        self.stats['rejected_results'] += 1
                        self._record({'kind':'plan_reject','channel':channel,'reason':'invalid_reference_progress_budget',
                                      'identity':pending.identity})
                        continue
                candidate = Candidate(channel, intent.stamp, intent.sequence,
                    intent.source.earliest_ns + INPUT_LIFETIME_NS, pending.activation_ns + self.period_ns,
                    tuple(start.position), tuple(start.velocity), tuple(start.acceleration),
                    (self.profile.raw["tracking_error_rad"],)*7,
                    self._candidate_caps[channel][0],self._candidate_caps[channel][1],pending.coupled_revision)
                if not self.supervisor.commit(candidate, now_ns, measured_acceleration=tuple(self.last_observation.arm_acceleration[SLICES[channel]]), path_and_brake_validated=True, submitted=pending.admission_token):
                    self.stats["rejected_results"] += 1
                    self._record({"kind":"plan_reject", "channel":channel, "reason":"authority_commit_reject", "identity":pending.identity,
                        "domain_reason":self.supervisor.events[-1].reason if self.supervisor.events else None,
                        "candidate_sequence":intent.sequence, "latest_sequence":self.supervisor.channels[channel].last_sequence,
                        "candidate_coupled_revision":pending.coupled_revision, "coupled_revision":self.supervisor.coupled_revision})
                    continue
                proof_deadline_ns = now_ns + math.floor(certificate.horizon_s * 1e9)
                pursuit_deadline_ns = now_ns + math.floor(horizons[channel] * 1e9)
                if progress_budget:
                    reference.commit(path,candidate.source_deadline_ns,
                                     pursuit_budget_ns=budgets[channel])
                else:
                    reference.commit(path, min(candidate.source_deadline_ns, pursuit_deadline_ns))
                self._reference_paths[channel]=(path,cached_path)
                # An activation slightly earlier than its proposed wall time may
                # otherwise let the other reference outrun its forecast cutoff.
                for other_channel in CHANNELS:
                    other_reference = self.references[other_channel]
                    if other_channel != channel and other_reference.mode == "pursuit":
                        if progress_budget:
                            other_reference.pursuit_budget_ns = min(other_reference.pursuit_budget_ns,
                                budgets[other_channel])
                        else:
                            other_reference.deadline_ns = min(other_reference.deadline_ns,
                                now_ns + math.floor(horizons[other_channel] * 1e9))
                self.certificate = certificate
                self.committed_sources[channel] = intent.source
                self._ever_authority = True
                self.stats["commits"] += 1
                self.stats["arm_commits"][channel] += 1
                self._request_wait_started[channel] = now_ns
                self._commit_preferred = "right" if channel == "left" else "left"
                self._record({"kind": "commit", "channel": channel, "input_source_ns": intent.source.original,
                    "sequence": intent.sequence, "commit_ns": now_ns, "source_deadline_ns": candidate.source_deadline_ns,
                    "planning_ns": result.finished_ns - result.started_ns, "certificate_ns": certificate.elapsed_ns,
                    "proof_deadline_ns": proof_deadline_ns, "pursuit_deadline_ns":reference.deadline_ns,
                    "reference_horizon_policy":getattr(self,'reference_horizon_policy','commit_wall_deadline_v1'),
                    "pursuit_budget_ns":reference.pursuit_budget_ns,
                    "coupled_pursuit_budgets_ns":{c:self.references[c].pursuit_budget_ns for c in CHANNELS},
                    "fresh_retry":pending.fresh_retry,
                    "latest_sequence":self.supervisor.channels[channel].latest.sequence,
                    "source_lag_upper_ns":0 if intent is self.supervisor.channels[channel].latest else
                        self.supervisor.channels[channel].latest.source.latest_ns-intent.source.earliest_ns,
                    "admission_policy":self.supervisor.candidate_admission_policy,
                    "submission_identity":pending.identity,
                    "admission_approval_sha256":self.profile.raw.get("candidate_admission_approval_sha256"),
                    "backend": certificate.backend})
            finally:
                self.supervisor.retire_submitted_candidate(pending.admission_token)

    def _schedule(self, now_ns):
        self._track_request_wait(now_ns)
        contexts = None
        ready = []
        for channel in self.workers:
            intent = self.supervisor.channels[channel].latest
            if intent is None or self.supervisor._intent_reason(intent, now_ns):
                if self.motion_policy != "position_target":
                    self._source_histories[channel].reset()
                continue
            if self.motion_policy != "position_target":
                self._source_histories[channel].observe(intent, now_ns)
            if channel in self.pending:
                continue
            key = (intent.stamp, intent.sequence)
            if key == self.last_submitted[channel]:
                continue
            source_end = (intent.source.earliest_ns + INPUT_LIFETIME_NS if self.motion_policy == "position_target"
                          else history_expiry(intent))
            if now_ns + (self.lead + 1) * self.period_ns >= source_end:
                continue
            ready.append((channel, intent, key))
        if self.planning_policy == "serialized_fair_v1":
            if self.pending:
                return
            preferred = self._planning_preferred
            retry = getattr(self,'_fresh_retry_channel',None)
            self._fresh_retry_channel = None
            retry_selected = False
            if (getattr(self,'source_lag_retry_policy','alternate_v1') == FRESH_RETRY_POLICY and
                    retry in CHANNELS and any(item[0] == retry for item in ready)):
                peer = self.references['right' if retry == 'left' else 'left']
                required = 2*self.period_ns+round(self.physics_dt*1e9)
                retry_selected = (peer.mode == 'pursuit' and peer.deadline_ns-now_ns >= required and
                                  peer.pursuit_budget_ns is not None and peer.pursuit_budget_ns >= required)
                if retry_selected:
                    preferred = retry
            ready.sort(key=lambda item:item[0] != preferred)
            if ready and ready[0][0] != preferred and now_ns < self._planning_preference_until_ns:
                preferred_intent = self.supervisor.channels[preferred].latest
                if preferred_intent is not None and not self.supervisor._intent_reason(preferred_intent, now_ns):
                    return
            # A refused offer consumes no pending slot. Try the other eligible
            # arm without waiting for the unavailable preferred worker.
        for channel, intent, key in ready:
            worker = self.workers[channel]
            delay_ns = self.lead * self.period_ns
            activation_ns = now_ns + delay_ns
            source_end = (intent.source.earliest_ns + INPUT_LIFETIME_NS if self.motion_policy == "position_target"
                          else history_expiry(intent))
            if activation_ns + self.period_ns >= source_end:
                continue
            if contexts is None:
                try:
                    contexts={side:self._reference_context(side) for side in CHANNELS}
                except ValueError as error:
                    self._non_timing_fault=True
                    self._fault("reference_context_missing",{"now_ns":now_ns,"reason":str(error)})
                    self.supervisor.set_health(now_ns,healthy=False)
                    self._synchronize_brakes()
                    return
            self.serial += 1
            identity = f"{channel}:{self.serial}"
            context_token=f"{identity}:{now_ns}:{self.supervisor.coupled_revision}"
            payload = {"qpos": self.last_observation.qpos, "goal": intent.goal,
                       "references":contexts,"submitted_ns":now_ns,"delay_s":delay_ns/1e9,
                       "context_token":context_token,"deadline_ns": activation_ns,
                       "horizon_s": min(self.profile.raw["max_candidate_s"], (source_end - activation_ns) / 1e9)}
            history_samples = 0
            if self.motion_policy != "position_target":
                history = self._source_histories[channel].snapshot()
                try:
                    packed_history = (encode_history(history) if self.history_clock_rate_bound_ppm is None
                        else encode_history(history,clock_rate_bound_ppm=self.history_clock_rate_bound_ppm))
                except (ValueError, TypeError, AttributeError, OverflowError):
                    self._source_histories[channel].reset()
                    history = ()
                    packed_history = (encode_history(history) if self.history_clock_rate_bound_ppm is None
                        else encode_history(history,clock_rate_bound_ppm=self.history_clock_rate_bound_ppm))
                history_samples = len(history)
                payload.update(intent=intent, source_history=packed_history)
            if worker.submit(Job(identity, activation_ns, payload)):
                other_channel = "right" if channel == "left" else "left"
                other_reference = self.references[other_channel]
                other_budget = (max(0,pursuit_remaining_ns(other_reference,now_ns)-delay_ns)
                                if other_reference.mode == 'pursuit' else 0)
                other_horizon = other_budget/1e9
                self.pending[channel] = Pending(identity, channel, intent, self.tick_index + self.lead,
                    activation_ns, self.supervisor.coupled_revision, None,
                    pursuit_horizons={channel:payload["horizon_s"], other_channel:other_horizon},context_token=context_token,
                    fresh_retry=self.planning_policy == 'serialized_fair_v1' and retry_selected and channel == retry)
                if getattr(self,'reference_horizon_policy','commit_wall_deadline_v1') == PROGRESS_BUDGET_POLICY:
                    self.pending[channel].pursuit_budgets_ns = {
                        channel:min(math.floor(self.profile.raw['max_candidate_s']*1e9),source_end-activation_ns),
                        other_channel:other_budget}
                if getattr(self,'reference_transition_policy',None) == FORECAST_BRAKE_POLICY:
                    expected={};quantum=round(self.physics_dt*1e9)
                    for side,ref in self.references.items():
                        if ref.mode == 'pursuit' and ref.pursuit_budget_ns is not None:
                            ordinary=pursuit_remaining_ns(ref,now_ns)
                            if ordinary < delay_ns:
                                expected[side]=ExpectedProgressBrake(ref.path,ref.elapsed,ref.deadline_ns,
                                    ordinary,ref.pursuit_budget_ns-ordinary,self.tick_index)
                    self.pending[channel].expected_progress_brakes=expected
                self.pending[channel].admission_token = self.supervisor.register_submitted_candidate(
                    identity, intent, self.tick_index+self.lead, activation_ns, activation_ns+self.period_ns,
                    self.supervisor.coupled_revision, context_token, now_ns)
                self.last_submitted[channel] = key
                if self.planning_policy == "serialized_fair_v1":
                    self._planning_preferred = other_channel
                    self._planning_preference_until_ns = activation_ns + FAIR_POLICY["maximum_preferred_wait_ns"]
                self.stats["jobs"] += 1
                self._record({"kind":"plan_submitted", "identity":identity, "channel":channel,
                    "input_source_ns":intent.source.original, "sequence":intent.sequence,
                    "submitted_ns":now_ns, "activation_ns":activation_ns, "activation_tick":self.tick_index+self.lead,
                    "submission_timing":getattr(worker,"last_submission_timing",None),
                    "coupled_revision":self.supervisor.coupled_revision, "horizon_s":payload["horizon_s"],
                    "motion_policy":self.motion_policy,"planning_policy":self.planning_policy,
                    "fresh_retry":self.pending[channel].fresh_retry,
                    "pursuit_horizons":self.pending[channel].pursuit_horizons,
                    "history_samples":history_samples})
                if self.planning_policy == "serialized_fair_v1":
                    break

    def _reference_context(self,channel):
        reference=self.references[channel]
        path_bytes=brake_initial=None
        if reference.mode=="pursuit":
            cached=self._reference_paths.get(channel)
            if cached is None or cached[0] is not reference.path:
                raise ValueError("committed_reference_cache_missing")
            path_bytes=cached[1]
        elif reference.mode=="braking":
            if type(reference.path) is not BrakeTrajectory:
                raise ValueError("unknown_analytic_brake")
            brake_initial=reference.path.initial
        return ReferenceContext(reference.mode,reference.state,reference.elapsed,reference.deadline_ns,path_bytes,brake_initial,
                                reference.pursuit_budget_ns)

    def _forecast_progress_brake(self,channel,reference,step_end,now_ns):
        """Only the exact predeclared finite-progress transition may survive.

        Expiry still begins braking before another ordinary step. A different
        cutoff or any permission cancellation still retires the pending proof.
        Matching is integer progress plus immutable path identity, no forecasting
        or native geometry work is added to the owner.
        """
        if (getattr(self,'reference_transition_policy',None) != FORECAST_BRAKE_POLICY or
                not reference.authority_boundary(self.physics_dt,step_end) or len(self.pending) != 1):
            return False
        pending=next(iter(self.pending.values()))
        expected=(pending.expected_progress_brakes or {}).get(channel)
        if (type(expected) is not ExpectedProgressBrake or expected.submission_tick != self.tick_index or
                reference.path is not expected.path or reference.deadline_ns != expected.deadline_ns or
                reference.pursuit_budget_ns != expected.remaining_ns or
                abs(reference.elapsed-expected.elapsed_s-expected.ordinary_ns/1e9)>1e-12):
            return False
        if not self.supervisor.forecast_progress_brake(channel,now_ns,submitted=pending.admission_token):
            return False
        del pending.expected_progress_brakes[channel]
        self._record({'kind':'forecast_reference_brake','channel':channel,'identity':pending.identity,
            'original_deadline_ns':reference.deadline_ns,'remaining_budget_ns':reference.pursuit_budget_ns,
            'ordinary_progress_ns':expected.ordinary_ns,'elapsed_s':reference.elapsed,
            'tick':self.tick_index,'now_ns':now_ns,'projected_step_end_ns':step_end,
            'coupled_revision':self.supervisor.coupled_revision})
        return True

    def _timing_fault(self, reason, now_ns, details):
        armed = self._ever_authority or bool(self.pending) or any(c.grabbed for c in self.supervisor.channels.values())
        self._ever_authority |= armed
        self.timing_ready = False
        self._timing_healthy_since_ns = None
        self._startup_timing_blocked = not armed and not self._non_timing_fault
        phase = "armed" if armed else "startup"
        key = "timing:"+reason+":"+phase
        if key not in self._guard_latched:
            self._guard_latched.add(key)
            self.stats["guard_faults"] += 1
            event = {"kind":"guard", "reason":reason, "phase":phase, "now_ns":now_ns,
                "selected_period_ns":self.period_ns,"selected_work_budget_ns":self.owner_budget_ns, "details":details,
                "reference":{c:{"position":self.references[c].state.position.tolist(),
                    "velocity":self.references[c].state.velocity.tolist(), "deadline_ns":self.references[c].deadline_ns,
                    "mode":self.references[c].mode} for c in CHANNELS},
                "committed_source_ns":{c:None if self.committed_sources[c] is None else self.committed_sources[c].original for c in CHANNELS}}
            self._fault(reason+"_"+phase, event)
            self._record(event)
        self.supervisor.set_health(now_ns, healthy=False)
        self._synchronize_brakes()

    def _timing_success(self, now_ns):
        if not self._startup_timing_blocked or self._ever_authority or self._non_timing_fault or not self.profile_admitted:
            return
        if self._timing_healthy_since_ns is None:
            self._timing_healthy_since_ns = now_ns
        elif now_ns-self._timing_healthy_since_ns >= 10*self.period_ns:
            self._startup_timing_blocked = False
            self.timing_ready = True
            self.supervisor.set_health(now_ns, healthy=True)
            self._record({"kind":"startup_timing_qualified", "now_ns":now_ns,
                          "continuous_healthy_ns":now_ns-self._timing_healthy_since_ns})

    def step(self, now_ns=None, *, owner_started_ns=None):
        if self.closed:
            raise RuntimeError("Runtime closed")
        started = time.monotonic_ns()
        if owner_started_ns is not None and (now_ns is not None or type(owner_started_ns) is not int or not 0<=owner_started_ns<=started):
            raise ValueError("invalid_local_owner_cycle_start")
        owner_started_ns = started if owner_started_ns is None else owner_started_ns
        owner_prelude_ns = started-owner_started_ns
        cpu_started = time.thread_time_ns()
        explicit_clock = now_ns is not None
        now_ns = started if now_ns is None else now_ns
        stages = {}
        stage_wall, stage_cpu = started, cpu_started
        def checkpoint(name):
            nonlocal stage_wall, stage_cpu
            wall, cpu = time.monotonic_ns(), time.thread_time_ns()
            entry = stages.setdefault(name,{"wall_ns":0,"thread_cpu_ns":0})
            entry["wall_ns"] += wall-stage_wall
            entry["thread_cpu_ns"] += cpu-stage_cpu
            stage_wall, stage_cpu = wall, cpu
        self._ever_authority |= bool(self.pending) or any(c.grabbed for c in self.supervisor.channels.values()) or self.neck is not None and self.neck.reference.mode=='pursuit'
        gap = None if self._last_step_start_ns is None else now_ns-self._last_step_start_ns
        self._last_step_start_ns = now_ns
        missed_tick = gap is not None and gap >= 2*self.period_ns
        owner_start=now_ns if explicit_clock else owner_started_ns
        if self.timing_limits['separate_ceiling']:
            gap=None if self._last_owner_start_ns is None else owner_start-self._last_owner_start_ns
            missed_tick=gap is not None and gap>self.timing_limits['start_gap_ns']
        self._last_owner_start_ns=owner_start
        if missed_tick:
            self.stats["missed_ticks"] += 1
            self._timing_fault("missed_executor_tick",now_ns,{"start_gap_ns":gap,"missed_slot_threshold_ns":self.timing_limits['start_gap_ns']})
        observed = self._observe(now_ns)
        checkpoint("observe")
        self.supervisor.tick(now_ns)
        self._measured_guard(observed,now_ns)
        self._synchronize_brakes()
        if not explicit_clock and time.monotonic_ns()-owner_started_ns>self.owner_budget_ns:
            self._timing_fault("executor_overrun",time.monotonic_ns(),
                {"elapsed_ns":time.monotonic_ns()-owner_started_ns,"owner_prelude_ns":owner_prelude_ns,"scope":"owner_cycle","stages":stages})
            now_ns=time.monotonic_ns()
        checkpoint("authority_and_measured_guard")
        self._poll()
        checkpoint("worker_poll")
        self._commit_due(now_ns,final=False,clock=None if explicit_clock else time.monotonic_ns)
        if not explicit_clock:
            now_ns = time.monotonic_ns()
        self._scene_guard(now_ns)
        self._synchronize_brakes()
        checkpoint("commit_and_scene_guard")
        self._schedule(now_ns)
        if self.neck is not None:self.neck.schedule(now_ns,owner_started_ns)
        checkpoint("planning_submit")
        if any(p.activation_tick == self.tick_index and p.result is None for p in self.pending.values()):
            self._poll()
            checkpoint("pre_actuation_worker_poll")
            admission_ns = now_ns if explicit_clock else time.monotonic_ns()
            self._commit_due(admission_ns,clock=None if explicit_clock else time.monotonic_ns)
            if not explicit_clock:
                now_ns = time.monotonic_ns()
            self._synchronize_brakes()
            checkpoint("pre_actuation_commit")
        for substep in range(self.physics_steps):
            substep_started = time.monotonic_ns()
            actuation_ns = now_ns+round(substep*self.physics_dt*1e9) if explicit_clock else substep_started
            # Re-evaluate actual wall time after IPC/planning/preemption. A
            # cached tick-start timestamp cannot renew pursuit after a stall.
            self.supervisor.tick(actuation_ns)
            if not explicit_clock and actuation_ns-owner_started_ns > self.owner_budget_ns:
                self._timing_fault("executor_overrun",actuation_ns,{"elapsed_ns":actuation_ns-owner_started_ns,
                    "owner_prelude_ns":owner_prelude_ns,"scope":"owner_cycle","stages":stages})
            self._synchronize_brakes()
            step_end = max(now_ns+round((substep+1)*self.physics_dt*1e9), actuation_ns+round(self.physics_dt*1e9))
            for channel in CHANNELS:
                reference = self.references[channel]
                if reference.authority_boundary(self.physics_dt,step_end):
                    if not self._forecast_progress_brake(channel,reference,step_end,actuation_ns):
                        self.supervisor._brake(channel,"pursuit_authority_boundary",actuation_ns,invalidate=False)
                    reference.brake()
            states = [self.references[c].advance(self.physics_dt,step_end) for c in CHANNELS]
            reference = np.concatenate([state.position for state in states])
            if self.controller_mode == "velocity_feedforward":
                reference = JointState(reference,np.concatenate([state.velocity for state in states]),np.concatenate([state.acceleration for state in states]))
            checkpoint("reference_and_expiry")
            if self.neck is not None:self.plant.neck_reference=self.neck.advance(self.physics_dt,step_end,actuation_ns)
            stepped = self.plant.step(reference)
            checkpoint("physics")
            acquisition_ns = step_end if explicit_clock else stepped.sample_ns
            observed = self._observe(acquisition_ns) if explicit_clock else self._observe(acquisition_ns,stepped)
            self.supervisor.tick(acquisition_ns)
            self._measured_guard(observed,acquisition_ns)
            if self.neck is not None:self.neck.guard(observed,acquisition_ns)
            self._scene_guard(acquisition_ns)
            self._synchronize_brakes()
            checkpoint("substep_observation_and_guard")
            self.stats["max_substep_ns"] = max(self.stats["max_substep_ns"],time.monotonic_ns()-substep_started)
        for channel in CHANNELS:
            if (self.references[channel].mode == "hold" and not self.supervisor.channels[channel].stationary and
                np.all(np.abs(observed.arm_acceleration[SLICES[channel]]) <= self.profile.raw["stationary_acceleration_rad_s2"])):
                sequence = self.supervisor.channels[channel].observation.sequence
                self.supervisor.mark_rest(channel,sequence,observed.sample_ns,braking_reference_complete=True)
        if self.candidate_commit_phase == 'end_of_submission_cycle_v1' and (self.pending or self.neck is not None and self.neck.pending):
            if not explicit_clock and self.candidate_commit_offset_ns:
                remaining_ns = owner_started_ns + self.candidate_commit_offset_ns - time.monotonic_ns()
                if remaining_ns > 0:
                    time.sleep(remaining_ns/1e9)
                checkpoint('paced_admission_slot')
            admission_ns = now_ns + self.period_ns if explicit_clock else time.monotonic_ns()
            self.supervisor.tick(admission_ns)
            self._synchronize_brakes()
            self._poll()
            self._commit_due(admission_ns,final=False,clock=None if explicit_clock else time.monotonic_ns,end_of_cycle=True)
            if self.neck is not None:self.neck.commit(admission_ns)
            # Admission can advance the supervisor's original owner clock.
            # Evaluate the following guard at a new real owner instant; the
            # explicitly supplied simulation clock retains its exact value.
            if not explicit_clock:
                admission_ns = time.monotonic_ns()
            self._scene_guard(admission_ns)
            self._synchronize_brakes()
            checkpoint('end_cycle_admission')
        self.tick_index += 1
        checkpoint("rest_admission")
        duration = time.monotonic_ns()-started
        self._record({"kind":"observation","time_ns":observed.sample_ns,"tick":self.tick_index,
            "simulation_time_s":observed.simulation_time_s,"position":observed.arm_position.tolist(),
            "velocity":observed.arm_velocity.tolist(),"acceleration":observed.arm_acceleration.tolist(),
            "reference":np.concatenate([self.references[c].state.position for c in CHANNELS]).tolist(),
            "modes":{c:self.references[c].mode for c in CHANNELS},"label":self.supervisor.status_label,
            "executor_ns":duration,"thread_cpu_ns":time.thread_time_ns()-cpu_started,"stages":stages,
            "owner_prelude_ns":owner_prelude_ns,"owner_elapsed_ns":time.monotonic_ns()-owner_started_ns,
            "committed_source_ns":{c:None if self.committed_sources[c] is None else self.committed_sources[c].original for c in CHANNELS}})
        checkpoint("diagnostics")
        duration = time.monotonic_ns()-started
        owner_duration = time.monotonic_ns()-owner_started_ns
        self.stats["max_step_ns"] = max(self.stats["max_step_ns"],duration)
        self.stats["max_owner_ns"] = max(self.stats.get("max_owner_ns",0),owner_duration)
        self.stats["period_overruns"] += owner_duration > self.period_ns
        self.stats['work_budget_overruns'] += owner_duration>self.owner_budget_ns
        for name, timing in stages.items():
            for kind in ("wall_ns","thread_cpu_ns"):
                key = "stage_max_"+kind
                self.stats[key][name] = max(self.stats[key].get(name,0),timing[kind])
        if not explicit_clock and owner_duration > self.owner_budget_ns:
            self._timing_fault("executor_overrun",time.monotonic_ns(),{"elapsed_ns":owner_duration,
                "owner_prelude_ns":owner_prelude_ns,"scope":"owner_cycle","stages":stages})
        elif not missed_tick:
            self._timing_success(observed.sample_ns)
        return observed

    def close(self):
        if self.closed:
            return {}
        self.closed = True
        for pending in self.pending.values():
            self.supervisor.retire_submitted_candidate(pending.admission_token)
        receipts={channel: worker.close() for channel, worker in self.workers.items()}
        if self.neck is not None:receipts['neck']=self.neck.close()
        return receipts

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
