"""Deterministic authority, freshness, cancellation and Stop contracts.

This module neither advances physics nor proves trajectory safety. A sole
executor calls it with immutable observations and qualified path candidates.
All times are integer nanoseconds in the executor monotonic domain, after
clock mapping. Networking, FK, collision proof and disk IO stay outside it.
"""
from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass, field
from enum import Enum
import math
from typing import Callable

from .mapping import Pose

MS = 1_000_000
INPUT_LIFETIME_NS = 200 * MS
INFLIGHT_SOURCE_LAG_NS = 40 * MS
INFLIGHT_POLICY = "submitted_original_intent_40ms_v1"
CORRELATED_INFLIGHT_POLICY = "submitted_source_rate_correlated_40ms_v2"
OWNER40_INFLIGHT_POLICY = "submitted_source_rate_correlated_80ms_v3"
OWNER40_INFLIGHT_REVISION = "e95cbcf4abd742f1311ce7c7365b5792924770a7022f20600f1329a49f3ff41b"
CORRELATED_INFLIGHT_POLICIES = (CORRELATED_INFLIGHT_POLICY, OWNER40_INFLIGHT_POLICY)
INFLIGHT_POLICIES = (INFLIGHT_POLICY, *CORRELATED_INFLIGHT_POLICIES)
FORECAST_BRAKE_POLICY = 'forecast_source_progress_brake_v2'
FEEDBACK_MAX_AGE_NS = 250 * MS
VIDEO_LIFETIME_NS = 500 * MS
RESET_HOLD_NS = 2_000 * MS


def _ns(value: int) -> None:
    if type(value) is not int or not 0 <= value <= (1 << 63)-1:
        raise ValueError("time/sequence must be a nonnegative integer")


def _identity(value: str) -> None:
    if not isinstance(value, str) or not value or len(value.encode("utf-8")) > 256:
        raise ValueError("identity must contain 1..256 UTF-8 bytes")


@dataclass(frozen=True)
class SourceTime:
    clock_epoch: str
    earliest_ns: int
    latest_ns: int
    proof_expires_ns: int
    original_ns: int | None = None

    def __post_init__(self) -> None:
        for value in (self.earliest_ns, self.latest_ns, self.proof_expires_ns):
            _ns(value)
        _identity(self.clock_epoch)
        if self.earliest_ns > self.latest_ns:
            raise ValueError("invalid clock interval")
        if self.original_ns is not None:
            _ns(self.original_ns)

    @property
    def original(self) -> int:
        return self.earliest_ns if self.original_ns is None else self.original_ns

    def valid(self, now_ns: int, epoch: str) -> bool:
        return self.clock_epoch == epoch and self.latest_ns <= now_ns <= self.proof_expires_ns

    def upper_age(self, now_ns: int) -> int:
        return now_ns - self.earliest_ns


@dataclass(frozen=True)
class GenerationStamp:
    session_epoch: str
    grab_generation: int
    stop_generation: int
    config_hash: str
    model_hash: str
    scene_revision: int
    calibration_revision: int

    def __post_init__(self) -> None:
        for value in (self.session_epoch, self.config_hash, self.model_hash):
            _identity(value)
        for value in (self.grab_generation, self.stop_generation, self.scene_revision, self.calibration_revision):
            _ns(value)


@dataclass(frozen=True)
class FrameReference:
    epoch: str
    frame_id: int
    profile_hash: str

    def __post_init__(self) -> None:
        _identity(self.epoch)
        _identity(self.profile_hash)
        _ns(self.frame_id)


@dataclass(frozen=True)
class PresentedFrame:
    reference: FrameReference
    presented_ns: int
    valid_until_ns: int

    def __post_init__(self) -> None:
        if not isinstance(self.reference, FrameReference):
            raise ValueError("exact frame reference required")
        _ns(self.presented_ns)
        _ns(self.valid_until_ns)
        if self.valid_until_ns < self.presented_ns:
            raise ValueError("presentation authorization ends before presentation")


@dataclass(frozen=True)
class Intent:
    channel: str
    participant_id: str
    stamp: GenerationStamp
    sequence: int
    source: SourceTime
    goal: Pose
    presented_frame: PresentedFrame
    robot_id: str

    def __post_init__(self) -> None:
        _identity(self.channel)
        _identity(self.participant_id)
        _identity(self.robot_id)
        _ns(self.sequence)
        if not isinstance(self.stamp, GenerationStamp) or not isinstance(self.source, SourceTime) or not isinstance(self.goal, Pose) or not isinstance(self.presented_frame, PresentedFrame):
            raise ValueError("intent requires typed immutable values")


@dataclass(frozen=True)
class SubmittedCandidate:
    """Owner-only one-use authority record. Never obtained from worker bytes.

    Object identity, rather than value equality, binds it to the Supervisor's
    sole retained submission. Numerical/reference proof is still separate.
    """
    identity: str
    intent: Intent
    activation_tick: int
    activation_ns: int
    planning_deadline_ns: int
    coupled_revision: int
    context_token: str


@dataclass(frozen=True)
class SubmittedCandidateBatch:
    """One complete-path job, exactly two owner-retained original members."""
    identity: str
    members: tuple[SubmittedCandidate, SubmittedCandidate]


@dataclass(frozen=True)
class Observation:
    channel: str
    sequence: int
    field_times: tuple[SourceTime, ...]
    position: tuple[float, ...]
    velocity: tuple[float, ...]
    effort: tuple[float, ...]

    def __post_init__(self) -> None:
        _ns(self.sequence)
        for name in ("position", "velocity", "effort"):
            values = tuple(map(float, getattr(self, name)))
            object.__setattr__(self, name, values)
            if not values or not all(map(math.isfinite, values)):
                raise ValueError("observed fields must be finite")
        object.__setattr__(self, "field_times", tuple(self.field_times))
        if len(self.position) != len(self.velocity) or len(self.position) != len(self.effort):
            raise ValueError("observation dimension mismatch")
        if len(self.field_times) != 3:
            raise ValueError("position, velocity and effort require original field times")


def _shared_field_time(observation: Observation) -> SourceTime | None:
    """One immutable acquisition can supply all three measured fields.

    This is identity deduplication within this observation, not a freshness
    cache. Every acquisition and later feedback check still uses its actual
    original time and current clock. Subclasses retain generic validation.
    """
    times = observation.field_times
    source = times[0]
    return source if type(source) is SourceTime and source is times[1] and source is times[2] else None


@dataclass(frozen=True)
class Candidate:
    channel: str
    stamp: GenerationStamp
    intent_sequence: int
    source_deadline_ns: int
    planning_deadline_ns: int
    origin_position: tuple[float, ...]
    origin_velocity: tuple[float, ...]
    origin_acceleration: tuple[float, ...]
    max_position_drift: tuple[float, ...]
    max_velocity_drift: tuple[float, ...]
    max_acceleration_drift: tuple[float, ...]
    coupled_revision: int

    def __post_init__(self) -> None:
        names = ("origin_position", "origin_velocity", "origin_acceleration",
                 "max_position_drift", "max_velocity_drift", "max_acceleration_drift")
        sizes = set()
        for name in names:
            values = tuple(float(v) for v in getattr(self, name))
            object.__setattr__(self, name, values)
            sizes.add(len(values))
            if not values or not all(math.isfinite(v) for v in values):
                raise ValueError("candidate origin/envelope must be finite")
            if name.startswith("max_") and min(values) < 0:
                raise ValueError("drift bounds must be nonnegative")
        if len(sizes) != 1:
            raise ValueError("candidate dimension mismatch")
        for value in (self.intent_sequence, self.source_deadline_ns, self.planning_deadline_ns, self.coupled_revision):
            _ns(value)


class MotionMode(str, Enum):
    HOLDING = "Holding"
    ACTIVE = "Active"
    BRAKING = "Stopping"


@dataclass
class Channel:
    generation: int = 0
    grip_pressed: bool = False
    release_required: bool = True
    acquire_edge: bool = False
    tracked: bool = False
    grabbed: bool = False
    anchor: Pose | None = None
    latest: Intent | None = None
    last_sequence: int = -1
    last_source_ns: int = -1
    last_committed_sequence: int = -1
    last_committed_source_ns: int = -1
    observation: Observation | None = None
    stationary: bool = False
    stationary_since_ns: int | None = None
    mode: MotionMode = MotionMode.HOLDING
    reason: str = "startup"
    brake_started_ns: int = 0
    history_reset_ns: int = 0


@dataclass(frozen=True)
class Event:
    time_ns: int
    kind: str
    channel: str | None
    reason: str
    session_epoch: str
    stop_generation: int
    sequence: int | None = None
    source_original_ns: int | None = None
    source_age_upper_ns: int | None = None


@dataclass(frozen=True)
class GrabAcknowledgment:
    action_id: str
    channel: str
    stamp: GenerationStamp
    measured_anchor: Pose


@dataclass(frozen=True)
class ResetRequest:
    request_id: int
    session_epoch: str
    stop_generation: int
    config_hash: str
    model_hash: str
    scene_revision: int
    calibration_revision: int
    requested_ns: int


class Supervisor:
    """Single-thread-owned domain. Concurrent callers must enqueue to its owner.

    Feedback skew and stationary tolerance are explicit simulation test values,
    not physical qualification. resolve_capture must consult the exact trusted
    capture registry, never the client's claimed capture time.
    """

    def __init__(self, *, robot_id: str, config_hash: str, model_hash: str,
                 source_clock_epoch: str, plant_clock_epoch: str,
                 resolve_capture: Callable[[FrameReference], SourceTime | None],
                 channels: tuple[str, ...] = ("left", "right"),
                 feedback_skew_ns: int = 2 * MS, stationary_velocity: float = 0.001,
                 event_capacity: int = 4096, session_capacity: int = 1024,
                 source_clock_capacity: int = 1024,
                 candidate_admission_policy: str = "strict_latest",
                 source_clock_rate_bound_ppm: int | None = None,
                 reference_transition_policy: str = 'invalidate_all_brakes_v1',
                 require_enable: bool = False,
                 presentation_policy: str = 'explicit_action_v1',
                 execution_video_policy: str = 'intent_frame_v1',
                 submission_policy: str = 'single_v1',initial_alignment_policy=None, latency_profile_name='local-v1') -> None:
        if not all((robot_id, config_hash, model_hash, source_clock_epoch, plant_clock_epoch)):
            raise ValueError("all identities required")
        for value in (robot_id, config_hash, model_hash, source_clock_epoch, plant_clock_epoch, *channels):
            _identity(value)
        if not channels or len(set(channels)) != len(channels):
            raise ValueError("unique nonempty supported channels required")
        _ns(feedback_skew_ns)
        if not math.isfinite(stationary_velocity) or stationary_velocity < 0 or event_capacity < 1 or session_capacity < 1 or type(source_clock_capacity) is not int or not 1 <= source_clock_capacity <= 1024:
            raise ValueError("invalid simulation observation profile")
        from .latency_profile import latency_profile
        self.latency_profile = latency_profile(latency_profile_name)
        self.robot_id, self.config_hash, self.model_hash = robot_id, config_hash, model_hash
        if presentation_policy not in('explicit_action_v1','admitted_intent_witness_v1'):
            raise ValueError('Explicit presentation evidence policy required')
        self.presentation_policy=presentation_policy
        if (execution_video_policy not in('intent_frame_v1','current_display_after_admission_v1')or
                execution_video_policy=='current_display_after_admission_v1'and presentation_policy!='admitted_intent_witness_v1'):
            raise ValueError('Explicit execution video evidence policy required')
        self.execution_video_policy=execution_video_policy
        if submission_policy not in ('single_v1','complete_bilateral_v1'):
            raise ValueError('Explicit submission grouping policy required')
        if submission_policy=='complete_bilateral_v1'and (set(channels)!={'left','right'}or candidate_admission_policy not in INFLIGHT_POLICIES):
            raise ValueError('Bilateral submission requires both channels and original in-flight admission')
        self.submission_policy=submission_policy
        if candidate_admission_policy not in ("strict_latest", *INFLIGHT_POLICIES):
            raise ValueError("Unknown candidate admission policy")
        if candidate_admission_policy in CORRELATED_INFLIGHT_POLICIES:
            if type(source_clock_rate_bound_ppm) is not int or not 0 <= source_clock_rate_bound_ppm <= 10000:
                raise ValueError('Correlated source lag requires a trusted clock rate bound')
        elif source_clock_rate_bound_ppm is not None:
            raise ValueError('Source clock correlation requires the explicit v2 policy')
        self.candidate_admission_policy = candidate_admission_policy
        if reference_transition_policy not in ('invalidate_all_brakes_v1',FORECAST_BRAKE_POLICY):
            raise ValueError('Unknown explicit reference transition policy')
        if reference_transition_policy == FORECAST_BRAKE_POLICY and candidate_admission_policy not in INFLIGHT_POLICIES:
            raise ValueError('Forecast reference transition requires an owned submitted context')
        self.reference_transition_policy = reference_transition_policy
        self.source_clock_rate_bound_ppm = source_clock_rate_bound_ppm
        self._submitted_candidate: SubmittedCandidate | SubmittedCandidateBatch | None = None
        self.source_clock_epoch, self.plant_clock_epoch = source_clock_epoch, plant_clock_epoch
        self.resolve_capture = resolve_capture
        self.channels = {name: Channel() for name in channels}
        self.feedback_skew_ns, self.stationary_velocity = feedback_skew_ns, stationary_velocity
        self.event_capacity, self.events_dropped = event_capacity, 0
        self.events: list[Event] = []
        self.owner: str | None = None
        self.session_epoch = ""
        self._used_sessions: set[str] = set()
        self.session_capacity = session_capacity
        self.source_clock_capacity = source_clock_capacity
        self._used_source_clocks = {source_clock_epoch}
        self.stop_generation = 0
        self.scene_revision = 0
        self.calibration_revision = 0
        self.translation_gain = 2.0
        self.coupled_revision = 0
        # A restored boolean must not erase an observed input-health loss.
        self.input_loss_revision = 0
        self._input_grip_rises = 0
        self.connected = self.calibrated = self.stop_latched = False
        if type(require_enable) is not bool:
            raise ValueError('explicit_enable_policy_required')
        # Legacy profiles retain their recorded policy. New workflow profiles
        # must explicitly require Y. This bit grants teleop, not motor support.
        self.require_enable = require_enable
        if initial_alignment_policy is not None and (initial_alignment_policy!='enable_reserved_revision_exact500ms_v1' or not require_enable):
            raise ValueError('explicit_initial_alignment_policy_required')
        self.initial_alignment_policy=initial_alignment_policy
        self._initial_alignment_reservation=None
        self.operator_enabled = not require_enable
        self._independent_health_revision = 0
        self._rejoin_health_fence = None
        self.focused = self.healthy = self.clock_valid = self.sticks_neutral = True
        self.presentation: PresentedFrame | None = None
        self._last_now_ns = 0
        self._actions: OrderedDict[str, GrabAcknowledgment | None] = OrderedDict()
        self._b_pressed = False
        self._stop_press_released = False
        self._gesture_start: int | None = None
        self._gesture_generation: int | None = None
        self._reset_health_until_ns: int | None = None
        self._reset_serial = 0
        self._acknowledged_reset = None
        self.pending_reset: ResetRequest | None = None

    def _time(self, now_ns: int) -> None:
        _ns(now_ns)
        if now_ns < self._last_now_ns:
            raise ValueError("executor monotonic clock regressed")
        if self._reset_health_until_ns is not None and now_ns >= self._reset_health_until_ns:
            self._cancel_reset()  # A later fresh packet cannot erase an unobserved health gap.
        self._last_now_ns = now_ns

    def _event(self, now_ns: int, kind: str, channel: str | None, reason: str,
               intent: Intent | None = None) -> None:
        if len(self.events) == self.event_capacity:
            del self.events[0]
            self.events_dropped += 1
        self.events.append(Event(now_ns, kind, channel, reason, self.session_epoch,
                                 self.stop_generation, intent.sequence if intent else None,
                                 intent.source.original if intent else None,
                                 intent.source.upper_age(now_ns) if intent else None))

    def _authority(self, participant_id: str, session_epoch: str) -> bool:
        return self.connected and participant_id == self.owner and session_epoch == self.session_epoch

    def stamp(self, channel: str) -> GenerationStamp:
        c = self.channels[channel]
        return GenerationStamp(self.session_epoch, c.generation, self.stop_generation,
                               self.config_hash, self.model_hash, self.scene_revision, self.calibration_revision)

    def _matches_stamp(self, stamp: GenerationStamp, channel: str) -> bool:
        """Compare the current authority tuple without allocating a new stamp."""
        return (type(stamp) is GenerationStamp and
                stamp.session_epoch == self.session_epoch and
                stamp.grab_generation == self.channels[channel].generation and
                stamp.stop_generation == self.stop_generation and
                stamp.config_hash == self.config_hash and stamp.model_hash == self.model_hash and
                stamp.scene_revision == self.scene_revision and
                stamp.calibration_revision == self.calibration_revision)

    def _remember(self, action_id: str, ack: GrabAcknowledgment | None) -> None:
        self._actions[action_id] = ack
        if len(self._actions) > 128:
            self._actions.popitem(last=False)

    def _cancel_reset(self) -> None:
        self._gesture_start = self._gesture_generation = None
        self._reset_health_until_ns = None
        self.pending_reset = None

    def _brake(self, channel: str, reason: str, now_ns: int, *, invalidate: bool) -> None:
        c = self.channels[channel]
        # Unannounced braking changes the coupled proof, including its peer's.
        self._submitted_candidate = None
        # Capture exact source values before changing state.
        self._event(now_ns, "brake", channel, reason, c.latest)
        c.history_reset_ns = now_ns
        if c.mode != MotionMode.BRAKING:
            c.brake_started_ns = now_ns
        c.mode, c.reason, c.stationary = MotionMode.BRAKING, reason, False
        c.stationary_since_ns = None
        if invalidate:
            c.generation += 1
            c.grabbed = c.acquire_edge = False
            c.release_required = True
            c.latest = c.anchor = None
            c.last_sequence = c.last_source_ns = -1
            c.last_committed_sequence = c.last_committed_source_ns = -1
        self.coupled_revision += 1

    def forecast_progress_brake(self, channel: str, now_ns: int, *, submitted) -> bool:
        """Begin a brake already present in the owner's submitted descriptor.

        This grants no motion. The numerical owner must match the original
        path, elapsed progress, budget, deadline and submission cycle first.
        Candidate admission still requires the original token, exact future
        origins and complete certificate. All unannounced brakes use _brake.
        """
        self._time(now_ns)
        if (self.reference_transition_policy != FORECAST_BRAKE_POLICY or
                channel not in self.channels or type(submitted) is not SubmittedCandidate or
                not self._registered_submission(submitted)):
            return False
        intent=submitted.intent
        if self._candidate_context_reason(intent.channel,intent.stamp,intent.sequence,
                intent.source.earliest_ns+self.latency_profile.input_ns,submitted.planning_deadline_ns,
                submitted.coupled_revision,now_ns,submitted) is not None:
            return False
        c=self.channels[channel]
        if not c.grabbed or c.mode != MotionMode.ACTIVE:
            return False
        self._event(now_ns,'brake',channel,'forecast_reference_boundary',c.latest)
        c.brake_started_ns=now_ns
        c.mode,c.reason,c.stationary=MotionMode.BRAKING,'forecast_reference_boundary',False
        c.stationary_since_ns=None
        return True

    def connect(self, participant_id: str, session_epoch: str, now_ns: int, *,
                authenticated: bool = False, preview: bool = False) -> bool:
        self._time(now_ns)
        _identity(participant_id)
        _identity(session_epoch)
        if not authenticated or preview or not participant_id or not session_epoch or self.connected or session_epoch in self._used_sessions or len(self._used_sessions) >= self.session_capacity:
            self._event(now_ns, "reject", None, "session_authority")
            return False
        self._used_sessions.add(session_epoch)
        self.owner, self.session_epoch, self.connected = participant_id, session_epoch, True
        # A fresh authenticated session fences every old packet. Its active
        # source clock is already used; do not allow A->B->A within a session.
        self._used_source_clocks = {self.source_clock_epoch}
        self.calibrated = False
        self.operator_enabled = not self.require_enable
        self.presentation = None
        self._actions.clear()
        self._cancel_reset()
        self._b_pressed = self._stop_press_released = False
        for name in self.channels:
            self._brake(name, "session_start", now_ns, invalidate=True)
            self.channels[name].tracked = False
        self._event(now_ns, "connect", None, "disarmed")
        return True

    def disconnect(self, session_epoch: str, now_ns: int) -> bool:
        self._time(now_ns)
        if not self.connected or session_epoch != self.session_epoch:
            return False  # Retired callback cannot alter current session.
        for name in self.channels:
            self._brake(name, "disconnect", now_ns, invalidate=True)
        self.connected = self.calibrated = False
        self.operator_enabled = not self.require_enable
        self.presentation = None
        self._cancel_reset()
        self._event(now_ns, "disconnect", None, "authority_lost")
        return True

    def _initial_alignment_context(self):
        return (self.owner,self.source_clock_epoch,self._reset_serial,self.input_loss_revision,
                tuple(self.stamp(side) for side in self.channels))

    def calibrate(self, participant_id: str, session_epoch: str, now_ns: int) -> bool:
        self._time(now_ns)
        if not self._authority(participant_id, session_epoch) or not self.healthy or not self.focused or not self.clock_valid:
            return False
        if any(c.grip_pressed or c.grabbed or not c.tracked for c in self.channels.values()):
            return False
        reserved=(self.initial_alignment_policy is not None and self.operator_enabled and
                  not self.calibrated and self._initial_alignment_reservation==self._initial_alignment_context())
        self._initial_alignment_reservation=None
        if not reserved:self.calibration_revision += 1
        self.calibrated = True
        self._cancel_reset()
        self._event(now_ns, "calibrate", None, "accepted")
        return True

    def enable_ready(self, now_ns: int) -> bool:
        """Read-only admission gates before the sole owner restores support."""
        self._time(now_ns)
        if (not self.require_enable or self.operator_enabled or
                not self.connected or
                self.stop_latched or not self.healthy or not self.focused or
                not self.clock_valid or not self.sticks_neutral or
                any(not c.tracked or c.grip_pressed or c.grabbed or not c.stationary
                    for c in self.channels.values()) or
                any(self._feedback_reason(name, now_ns) for name in self.channels) or
                self._video_reason(self.presentation, now_ns)):
            return False
        rest_check = getattr(self, 'auxiliary_rest_check', None)
        if rest_check is not None and not rest_check(now_ns):
            return False
        return True

    def enable_operation(self, participant_id: str, session_epoch: str,
                         now_ns: int, *, support_enabled: bool) -> bool:
        """Trusted sole owner's support confirmation, never an SDK call.

        Enable holds the measured pose. Fresh session alignment and direct
        acquisition still follow; no cached wrist/head target is restored.
        """
        self._time(now_ns)
        if support_enabled is not True or not self._authority(participant_id, session_epoch) or not self.enable_ready(now_ns):
            return False
        self.operator_enabled = True
        self.calibrated = False
        self.calibration_revision += 1
        self._cancel_reset()
        for name in self.channels:
            self._brake(name, 'enable_requires_fresh_acquisition', now_ns, invalidate=True)
        self._initial_alignment_reservation=(self._initial_alignment_context()
            if self.initial_alignment_policy is not None else None)
        self._event(now_ns, 'enable', None, 'support_confirmed_without_motion')
        return True

    def enable_collision_recovery(self, participant_id, session_epoch, now_ns, *, support_enabled):
        """Trusted owner: fresh Y + qualified direct grab, never a Stop reset.

        Existing support and coherent health remain mandatory. A new direct
        measured anchor establishes this recovery mapping without a rest gate;
        disabled generations remain fenced. The owner supplies all original
        Y/grip/presentation/continuity checks and rolls back on failed acquisition.
        """
        self._time(now_ns)
        if (support_enabled is not True or not self.require_enable or
                not self._authority(participant_id, session_epoch) or self.stop_latched or
                not self.healthy or not self.focused or not self.clock_valid or
                any(not c.tracked for c in self.channels.values()) or
                any(self._feedback_reason(name, now_ns) for name in self.channels) or
                self._video_reason(self.presentation, now_ns)):
            return False
        self.operator_enabled = self.calibrated = True
        self._cancel_reset()
        self._event(now_ns, 'collision_recovery', None, 'qualified_direct_grab')
        return True

    def disable_operation(self, participant_id: str, session_epoch: str,
                          now_ns: int) -> bool:
        """Remove teleop authority; parking/motor-off completion is separate."""
        self._time(now_ns)
        if not self.require_enable or not self._authority(participant_id, session_epoch):
            return False
        self.operator_enabled = False
        self.calibrated = False
        self.calibration_revision += 1
        self._cancel_reset()
        for name in self.channels:
            self._brake(name, 'disable_requested', now_ns, invalidate=True)
        self._event(now_ns, 'disable', None, 'teleop_revoked_park_pending')
        return True

    def configure_mapping(self, translation_gain: float, participant_id: str,
                          session_epoch: str, now_ns: int) -> bool:
        """Explicit released-only gain change; recenter uses calibrate()."""
        self._time(now_ns)
        if not math.isfinite(translation_gain) or translation_gain <= 0:
            raise ValueError("gain must be finite and positive")
        if not self._authority(participant_id, session_epoch) or any(c.grip_pressed or c.grabbed for c in self.channels.values()):
            return False
        self.translation_gain = float(translation_gain)
        self.calibration_revision += 1
        self._cancel_reset()
        self._event(now_ns, "mapping_changed", None, "explicit_released_gain")
        return True

    def revise(self, now_ns: int, *, config_hash: str | None = None,
               model_hash: str | None = None, scene_revision: int | None = None,
               source_clock_epoch: str | None = None) -> None:
        """Trusted local configuration/scene/clock owner invalidates old work."""
        self._time(now_ns)
        if source_clock_epoch is not None:
            _identity(source_clock_epoch)
            if source_clock_epoch in self._used_source_clocks:
                raise ValueError("source clock epoch cannot be reused in a session")
            if len(self._used_source_clocks) >= self.source_clock_capacity:
                # No eviction can reopen old source packets. Retire authority
                # and require a fresh session before allocating more epochs.
                if self.connected:
                    self.disconnect(self.session_epoch,now_ns)
                raise ValueError("source clock epoch capacity requires a fresh session")
        if config_hash is not None:
            if not config_hash:
                raise ValueError("config hash required")
            self.config_hash = config_hash
        if model_hash is not None:
            if not model_hash:
                raise ValueError("model hash required")
            self.model_hash = model_hash
        if scene_revision is not None:
            if scene_revision <= self.scene_revision:
                raise ValueError("scene revision must advance")
            self.scene_revision = scene_revision
        if source_clock_epoch is not None:
            self.source_clock_epoch = source_clock_epoch
            self._used_source_clocks.add(source_clock_epoch)
        self.calibrated = False
        self._cancel_reset()
        for name in self.channels:
            self._brake(name, "revision_changed", now_ns, invalidate=True)
        if self.require_enable:
            self.operator_enabled = False

    @property
    def healthy(self):
        return self._independent_healthy and self._rejoin_health_fence is None

    @healthy.setter
    def healthy(self, value):
        self._independent_healthy = bool(value)
        self._independent_health_revision += 1

    def begin_rejoin_health_fence(self, owner, now_ns):
        """Keep rejoin separate from independent health; only the owner may release it."""
        self._time(now_ns)
        if self._rejoin_health_fence is not None or not self._independent_healthy:
            raise ValueError('rejoin_health_fence_requires_independent_health')
        self._rejoin_health_fence = (owner, self._independent_health_revision)
        self.input_loss_revision += 1
        self.set_health(now_ns)

    def rejoin_health_fence_matches(self, owner):
        fence = self._rejoin_health_fence
        return bool(fence is not None and fence[0] is owner and self._independent_healthy
                    and fence[1] == self._independent_health_revision)

    def end_rejoin_health_fence(self, owner, now_ns):
        self._time(now_ns)
        if not self.rejoin_health_fence_matches(owner) or not owner._health_release_authorized:
            raise ValueError('rejoin_health_fence_invalid')
        if not owner._health_release_permitted(now_ns):
            return None
        release_ns = owner._fresh_health_release_time(now_ns)
        if release_ns is None or not self.rejoin_health_fence_matches(owner):
            return None
        self._time(release_ns)
        self._rejoin_health_fence = None
        self.set_health(release_ns)
        return release_ns

    def set_health(self, now_ns: int, *, healthy: bool | None = None,
                   focused: bool | None = None, clock_valid: bool | None = None,
                   sticks_neutral: bool | None = None) -> None:
        self._time(now_ns)
        if any(value is not None and not value and getattr(self, name) for name, value in
               (("healthy", healthy), ("focused", focused), ("clock_valid", clock_valid))):
            self.input_loss_revision += 1
        for name, value in (("healthy", healthy), ("focused", focused), ("clock_valid", clock_valid), ("sticks_neutral", sticks_neutral)):
            if value is not None:
                setattr(self, name, bool(value))
        if not self.healthy or not self.focused or not self.clock_valid:
            self._cancel_reset()
            for name, channel in self.channels.items():
                if channel.grabbed or channel.mode == MotionMode.ACTIVE:
                    self._brake(name, "health_lost", now_ns, invalidate=True)
        if not self.sticks_neutral:
            self._cancel_reset()

    def set_tracking(self, channel: str, tracked: bool, now_ns: int) -> None:
        self._time(now_ns)
        c = self.channels[channel]
        if c.tracked and not tracked:
            self.input_loss_revision += 1
            self._brake(channel, "tracking_lost", now_ns, invalidate=True)
            self._cancel_reset()
        c.tracked = tracked

    def observe(self, observation: Observation, now_ns: int) -> bool:
        self._time(now_ns)
        if observation.channel not in self.channels:
            return False
        c = self.channels[observation.channel]
        previous = c.observation
        source = _shared_field_time(observation)
        if source is None:
            valid = all(t.valid(now_ns, self.plant_clock_epoch) and t.upper_age(now_ns) <= FEEDBACK_MAX_AGE_NS for t in observation.field_times)
            valid &= max(t.latest_ns for t in observation.field_times) - min(t.earliest_ns for t in observation.field_times) <= self.feedback_skew_ns
        else:
            valid = source.valid(now_ns, self.plant_clock_epoch) and source.upper_age(now_ns) <= FEEDBACK_MAX_AGE_NS
            valid &= source.latest_ns-source.earliest_ns <= self.feedback_skew_ns
        if previous:
            valid &= observation.sequence > previous.sequence
            old_source = _shared_field_time(previous) if source is not None else None
            if old_source is not None:
                valid &= source.original > old_source.original
            else:
                valid &= all(new.original > old.original for new, old in zip(observation.field_times, previous.field_times))
        if not valid:
            self._brake(observation.channel, "invalid_observation", now_ns, invalidate=True)
            self._cancel_reset()
            return False
        c.observation = observation
        if any(abs(v) > self.stationary_velocity for v in observation.velocity):
            c.stationary = False
            c.stationary_since_ns = None
            self._cancel_reset()
        self._extend_reset_health(now_ns)
        return True

    def _feedback_reason(self, channel: str, now_ns: int) -> str | None:
        observation = self.channels[channel].observation
        if observation is None:
            return "feedback_missing"
        source = _shared_field_time(observation)
        if source is not None:
            if not self.clock_valid or not source.valid(now_ns, self.plant_clock_epoch):
                return "feedback_clock"
            if source.upper_age(now_ns) > FEEDBACK_MAX_AGE_NS:
                return "feedback_stale"
            return None
        if not self.clock_valid or any(not t.valid(now_ns, self.plant_clock_epoch) for t in observation.field_times):
            return "feedback_clock"
        if any(t.upper_age(now_ns) > FEEDBACK_MAX_AGE_NS for t in observation.field_times):
            return "feedback_stale"
        return None

    def _video_reason(self, frame: PresentedFrame | None, now_ns: int) -> str | None:
        if frame is None or frame.presented_ns > now_ns or now_ns >= frame.valid_until_ns:
            return "presentation_missing_or_expired"
        capture = self.resolve_capture(frame.reference)
        if capture is None:
            return "capture_unknown"
        if not self.clock_valid or not capture.valid(now_ns, self.plant_clock_epoch):
            return "capture_clock"
        if capture.latest_ns > frame.presented_ns:
            return "presentation_before_capture"
        if capture.upper_age(now_ns) >= self.latency_profile.video_ns:
            return "video_stale"
        return None

    def present(self, frame: PresentedFrame, participant_id: str, session_epoch: str, now_ns: int) -> bool:
        self._time(now_ns)
        if not self._authority(participant_id, session_epoch) or self._video_reason(frame, now_ns):
            return False
        if self.presentation and frame.presented_ns < self.presentation.presented_ns:
            return False
        self.presentation = frame
        self._extend_reset_health(now_ns)
        return True

    def _execution_video_reason(self, admitted_frame: PresentedFrame, now_ns: int) -> str | None:
        # Input admission already checked its exact original display witness.
        # The explicit current-display policy keeps that evidence immutable,
        # while ongoing execution checks what the operator is now viewing.
        frame=self.presentation if self.execution_video_policy=='current_display_after_admission_v1'else admitted_frame
        return self._video_reason(frame,now_ns)

    def admit_presented_witness(self,frame,participant_id,session_epoch,now_ns):
        """Reuse an admitted intent's ORIGINAL display witness, never its receipt.

        The same exact registry, clock, epoch, order and500ms capture checks
        apply. An older/expired frame cannot renew newer viewing evidence.
        This grants no input, grab, Enable or motion authority.
        """
        if self.presentation_policy!='admitted_intent_witness_v1':return False
        return self.present(frame,participant_id,session_epoch,now_ns)

    def grip(self, channel: str, pressed: bool, participant_id: str, session_epoch: str, now_ns: int) -> bool:
        self._time(now_ns)
        if channel not in self.channels or not self._authority(participant_id, session_epoch):
            return False
        c = self.channels[channel]
        rising = pressed and not c.grip_pressed
        if rising:
            self.input_loss_revision += 1
            self._input_grip_rises += 1
        c.grip_pressed = pressed
        if not pressed:
            if c.grabbed:
                self._brake(channel, "grip_release", now_ns, invalidate=True)
            if c.tracked and self.focused:
                c.release_required = False
            c.acquire_edge = False
        else:
            c.acquire_edge |= rising and not c.release_required
            self._cancel_reset()
        return True

    def _common_reason(self) -> str | None:
        if not self.connected:
            return "disconnected"
        if self.stop_latched:
            return "stop_latched"
        if not self.operator_enabled:
            return 'teleop_disabled'
        if not self.calibrated:
            return "uncalibrated"
        if not self.healthy or not self.focused or not self.clock_valid:
            return "health_lost"
        return None

    def begin_grab(self, channel: str, action_id: str, participant_id: str,
                   expected: GenerationStamp, measured_anchor: Pose,
                   observation_sequence: int, now_ns: int, *, geometry_qualified: bool = False) -> GrabAcknowledgment | None:
        self._time(now_ns)
        _identity(action_id)
        if channel not in self.channels or not self._authority(participant_id, expected.session_epoch):
            return None
        if action_id in self._actions:
            prior = self._actions[action_id]
            return prior if prior and prior.channel == channel and prior.stamp == self.stamp(channel) else None
        c = self.channels[channel]
        if (not action_id or expected != self.stamp(channel) or self._common_reason() or
            self._feedback_reason(channel, now_ns) or self._video_reason(self.presentation, now_ns) or
            not c.tracked or not c.grip_pressed or c.release_required or not c.acquire_edge or c.grabbed or
            not geometry_qualified or c.observation is None or observation_sequence != c.observation.sequence):
            self._event(now_ns, "reject", channel, "begin_grab")
            return None
        c.generation += 1
        c.grabbed, c.acquire_edge, c.anchor = True, False, measured_anchor
        c.latest = None
        c.last_sequence = c.last_source_ns = -1
        ack = GrabAcknowledgment(action_id, channel, self.stamp(channel), measured_anchor)
        self._remember(action_id, ack)
        self._event(now_ns, "begin_grab", channel, "acknowledged_measured_anchor")
        return ack

    def _intent_reason(self, intent: Intent, now_ns: int, *, admission=False) -> str | None:
        if intent.robot_id != self.robot_id:
            return "robot_identity"
        if intent.channel not in self.channels:
            return "unsupported_channel"
        c = self.channels[intent.channel]
        if not self._authority(intent.participant_id, intent.stamp.session_epoch):
            return "authority"
        if not self._matches_stamp(intent.stamp,intent.channel):
            return "generation"
        common = self._common_reason()
        if common:
            return common
        if not c.grabbed or not c.grip_pressed or not c.tracked:
            return "grab_inactive"
        if not intent.source.valid(now_ns, self.source_clock_epoch):
            return "source_clock"
        if intent.source.upper_age(now_ns) >= self.latency_profile.input_ns:
            return "source_expired"
        return self._feedback_reason(intent.channel, now_ns) or (
            self._video_reason(intent.presented_frame,now_ns)if admission else self._execution_video_reason(intent.presented_frame,now_ns))

    def submit_intent(self, intent: Intent, now_ns: int) -> bool:
        self._time(now_ns)
        reason = self._intent_reason(intent, now_ns,admission=True)
        if reason is None:
            c = self.channels[intent.channel]
            if intent.sequence <= c.last_sequence or intent.source.original <= c.last_source_ns:
                reason = "source_replay_or_order"
        if reason:
            self._event(now_ns, "reject", intent.channel, reason, intent)
            return False
        c.latest = intent
        c.last_sequence, c.last_source_ns = intent.sequence, intent.source.original
        self.admit_presented_witness(intent.presented_frame,intent.participant_id,intent.stamp.session_epoch,now_ns)
        self._event(now_ns, "intent", intent.channel, "latest_replaced", intent)
        return True

    def admit_guarded_target(self, intent, now_ns, *, submitted_ns, worker_deadline_ns,
                             identity, region_identity, local_guard_validated=False):
        """New target-only path; no trajectory certificate or legacy token implied.

        The owner still guards EVERY following physics interval. This method
        records only original input authority for an independent arm target.
        """
        self._time(now_ns)
        if type(intent)is not Intent or intent.channel not in self.channels:return False
        _identity(identity);_identity(region_identity)
        c=self.channels[intent.channel];latest=c.latest
        reason=self._intent_reason(intent,now_ns)
        if reason is None and (type(submitted_ns)is not int or type(worker_deadline_ns)is not int or
                not 0<=submitted_ns<=now_ns<worker_deadline_ns<=min(submitted_ns+40_000_000,intent.source.earliest_ns+self.latency_profile.input_ns)):
            reason="guarded_target_deadline"
        if reason is None and (latest is None or intent.sequence>latest.sequence or
                intent.source.original>latest.source.original or
                intent.sequence<=c.last_committed_sequence or intent.source.original<=c.last_committed_source_ns):
            reason="candidate_commit_order"
        if reason is None and self._intent_reason(latest,now_ns):reason="latest_intent_invalid"
        if reason is None:
            lag=0 if intent is latest else self._submitted_source_lag_ns(latest.source,intent.source)
            if not 0<=lag<=80_000_000:reason="candidate_source_lag"
        if reason is None and local_guard_validated is not True:reason="guarded_target_region"
        if reason:
            self._event(now_ns,"reject",intent.channel,reason,intent);return False
        c.last_committed_sequence,c.last_committed_source_ns=intent.sequence,intent.source.original
        c.mode,c.reason,c.stationary=MotionMode.ACTIVE,"guarded_target",False;c.stationary_since_ns=None
        self.coupled_revision+=1
        self._event(now_ns,"guarded_target",intent.channel,region_identity,intent)
        return True

    def register_submitted_candidate(self, identity: str, intent: Intent, activation_tick: int,
                                     activation_ns: int, planning_deadline_ns: int,
                                     coupled_revision: int, context_token: str, now_ns: int):
        """Owner calls only after successful worker submission, never on return.

        Runtime separately admits the approved 50 Hz serialized configuration.
        One retained record bounds memory and prevents a trajectory backlog.
        """
        self._time(now_ns)
        if self.candidate_admission_policy == "strict_latest":
            return None
        _identity(identity)
        _identity(context_token)
        for value in (activation_tick, activation_ns, planning_deadline_ns, coupled_revision):
            _ns(value)
        if (self._submitted_candidate is not None or type(intent) is not Intent or
                intent.channel not in self.channels or self.channels[intent.channel].latest is not intent or
                self._intent_reason(intent, now_ns) or coupled_revision != self.coupled_revision or
                not now_ns < activation_ns < planning_deadline_ns <= intent.source.earliest_ns + self.latency_profile.input_ns):
            raise ValueError("Invalid original submitted candidate context")
        c = self.channels[intent.channel]
        if intent.sequence <= c.last_committed_sequence or intent.source.original <= c.last_committed_source_ns:
            raise ValueError("Submitted candidate cannot replay committed input")
        token = SubmittedCandidate(identity, intent, activation_tick, activation_ns,
                                   planning_deadline_ns, coupled_revision, context_token)
        self._submitted_candidate = token
        return token

    def retire_submitted_candidate(self, token):
        if token is self._submitted_candidate or self._registered_submission(token):
            self._submitted_candidate = None

    def _registered_submission(self, token):
        retained=self._submitted_candidate
        return type(token)is SubmittedCandidate and (token is retained or
            type(retained)is SubmittedCandidateBatch and any(token is member for member in retained.members))

    def register_submitted_batch(self, identity, intents, activation_tick, activation_ns,
                                 planning_deadline_ns, coupled_revision, context_token, now_ns):
        if (self.submission_policy!='complete_bilateral_v1' or self._submitted_candidate is not None or
                type(intents)is not tuple or len(intents)!=2 or
                any(type(i)is not Intent for i in intents)or tuple(i.channel for i in intents)!=('left','right')):
            raise ValueError('one_complete_bilateral_submission_required')
        _identity(identity)
        members=[]
        try:
            # Registration grants no motion. Reuse every original single-
            # member validation, then publish one complete record atomically.
            for intent in intents:
                members.append(self.register_submitted_candidate(identity,intent,activation_tick,
                    activation_ns,planning_deadline_ns,coupled_revision,context_token,now_ns))
                self._submitted_candidate=None
        except BaseException:
            self._submitted_candidate=None
            raise
        batch=SubmittedCandidateBatch(identity,tuple(members));self._submitted_candidate=batch
        return batch

    def _candidate_context_reason(self, channel, stamp, intent_sequence,
                                  source_deadline_ns, planning_deadline_ns, coupled_revision, now_ns,
                                  submitted=None):
        if channel not in self.channels:
            return "unsupported_channel"
        c = self.channels[channel]
        latest = intent = c.latest
        reason = None if latest else "intent_missing"
        if latest:
            reason = self._intent_reason(latest, now_ns)
        if self.candidate_admission_policy in INFLIGHT_POLICIES:
            if not self._registered_submission(submitted):
                return reason or "candidate_submission_token"
            intent = submitted.intent
            if (intent.channel != channel or submitted.planning_deadline_ns != planning_deadline_ns or
                    submitted.coupled_revision != coupled_revision):
                return reason or "candidate_submission_context"
            if reason is None:
                reason = self._intent_reason(intent, now_ns)
            if reason is None and (intent.sequence <= c.last_committed_sequence or
                    intent.source.original <= c.last_committed_source_ns or
                    intent.sequence > latest.sequence or intent.source.original > latest.source.original):
                reason = "candidate_commit_order"
            # Use mapped interval extremes; original remote clocks are never
            # re-stamped. Equal identity has zero supersession lag.
            if reason is None:
                lag = 0 if intent is latest else self._submitted_source_lag_ns(latest.source,intent.source)
                limit = 80 * MS if self.candidate_admission_policy == OWNER40_INFLIGHT_POLICY else INFLIGHT_SOURCE_LAG_NS
                if lag < 0 or lag > limit:
                    reason = "candidate_source_lag"
        if reason is None and (not self._matches_stamp(stamp,channel) or intent_sequence != intent.sequence):
            reason = "candidate_generation"
        if reason is None and (source_deadline_ns != intent.source.earliest_ns + self.latency_profile.input_ns or
                               now_ns >= source_deadline_ns or now_ns >= planning_deadline_ns):
            reason = "candidate_deadline"
        if reason is None and coupled_revision != self.coupled_revision:
            reason = "candidate_proof"
        return reason

    def _submitted_source_lag_ns(self, latest, older):
        # SourceClockProof authenticates the epoch and enforces this session's
        # rate bound before input admission. A shared unknown clock offset
        # cancels between original times; it is not two independent offsets.
        # Absolute source age/expiry still uses the original mapped extrema.
        if (self.candidate_admission_policy in CORRELATED_INFLIGHT_POLICIES and
                latest.clock_epoch == older.clock_epoch == self.source_clock_epoch and
                latest.original_ns is not None and older.original_ns is not None):
            delta=latest.original_ns-older.original_ns
            if delta<0:return -1
            denominator=1_000_000-self.source_clock_rate_bound_ppm
            return (delta*1_000_000+denominator-1)//denominator
        return latest.latest_ns-older.earliest_ns

    def precheck_candidate(self, channel, stamp, intent_sequence, source_deadline_ns,
                           planning_deadline_ns, coupled_revision, now_ns, *, submitted=None) -> bool:
        """Reject obsolete context before decoding a worker's numerical graph.

        This never grants motion. Commit repeats the same checks and additionally
        requires the actual numerical proof and measured state drift checks.
        """
        self._time(now_ns)
        reason = self._candidate_context_reason(channel, stamp, intent_sequence,
            source_deadline_ns, planning_deadline_ns, coupled_revision, now_ns, submitted)
        if reason:
            self._event(now_ns, "reject", channel, reason,
                        submitted.intent if type(submitted) is SubmittedCandidate else
                        self.channels[channel].latest if channel in self.channels else None)
            self.retire_submitted_candidate(submitted)
        return reason is None

    def _commit_check(self,candidate,now_ns,measured_acceleration,path_and_brake_validated,submitted):
        if candidate.channel not in self.channels:
            return None,'unsupported_channel'
        c = self.channels[candidate.channel]
        intent, observed = c.latest, c.observation
        if self.candidate_admission_policy in INFLIGHT_POLICIES and type(submitted) is SubmittedCandidate:
            intent = submitted.intent
        reason = self._candidate_context_reason(candidate.channel, candidate.stamp, candidate.intent_sequence,
            candidate.source_deadline_ns, candidate.planning_deadline_ns, candidate.coupled_revision, now_ns, submitted)
        if reason is None and not path_and_brake_validated:
            reason = "candidate_proof"
        if reason is None:
            for actual, origin, tolerance in ((observed.position, candidate.origin_position, candidate.max_position_drift),
                                               (observed.velocity, candidate.origin_velocity, candidate.max_velocity_drift),
                                               (measured_acceleration, candidate.origin_acceleration, candidate.max_acceleration_drift)):
                if len(actual) != len(origin) or any(not math.isfinite(a) or abs(a-b) > limit for a, b, limit in zip(actual, origin, tolerance)):
                    reason = "candidate_state_drift"
                    break
        return intent,reason

    def _commit_apply(self,candidate,intent,now_ns):
        c=self.channels[candidate.channel]
        if self.candidate_admission_policy in INFLIGHT_POLICIES:
            c.last_committed_sequence,c.last_committed_source_ns=intent.sequence,intent.source.original
        c.mode,c.reason,c.stationary=MotionMode.ACTIVE,'executing',False
        c.stationary_since_ns=None
        self._event(now_ns,'commit',candidate.channel,'admitted',intent)

    def commit(self, candidate: Candidate, now_ns: int, *, measured_acceleration: tuple[float, ...],
               path_and_brake_validated: bool = False, submitted=None) -> bool:
        """Single-path admission; complete bilateral submissions use commit_batch."""
        self._time(now_ns)
        if candidate.channel not in self.channels:return False
        if type(self._submitted_candidate)is SubmittedCandidateBatch:
            return False  # A member can never partially consume a joint proof.
        intent,reason=self._commit_check(candidate,now_ns,measured_acceleration,path_and_brake_validated,submitted)
        if reason:
            self._event(now_ns, "reject", candidate.channel, reason, intent)
            self.retire_submitted_candidate(submitted)
            return False
        self.retire_submitted_candidate(submitted)
        self.coupled_revision += 1
        self._commit_apply(candidate,intent,now_ns)
        return True

    def commit_batch(self,candidates,now_ns,*,measured_accelerations,path_and_brake_validated=False,submitted=None):
        """Precheck both original members before one indivisible authority change."""
        self._time(now_ns)
        if (self.submission_policy!='complete_bilateral_v1'or type(submitted)is not SubmittedCandidateBatch or
                submitted is not self._submitted_candidate or type(candidates)is not tuple or len(candidates)!=2 or
                any(type(c)is not Candidate for c in candidates)or tuple(c.channel for c in candidates)!=('left','right')or
                type(measured_accelerations)is not tuple or len(measured_accelerations)!=2):
            return False
        prepared=[]
        for candidate,acceleration,member in zip(candidates,measured_accelerations,submitted.members):
            intent,reason=self._commit_check(candidate,now_ns,acceleration,path_and_brake_validated,member)
            if reason:
                self._event(now_ns,'reject',candidate.channel,reason,intent)
                self.retire_submitted_candidate(submitted)
                return False
            prepared.append((candidate,intent))
        self.retire_submitted_candidate(submitted)
        self.coupled_revision+=1
        for candidate,intent in prepared:self._commit_apply(candidate,intent,now_ns)
        return True

    def tick(self, now_ns: int) -> None:
        self._time(now_ns)
        for name, c in self.channels.items():
            if c.grabbed and c.mode != MotionMode.ACTIVE:
                # Braking or holding cannot preserve a grab across loss of
                # actual feedback or the currently presented image. Ordinary
                # input expiry alone retains the intact-grab catch-up policy.
                reason = self._feedback_reason(name, now_ns) or self._video_reason(self.presentation, now_ns)
                if reason:
                    self._brake(name, reason, now_ns, invalidate=True)
            elif c.latest is not None and c.mode == MotionMode.ACTIVE:
                reason = self._intent_reason(c.latest, now_ns)
                if reason:
                    self._brake(name, reason, now_ns, invalidate=reason != "source_expired")
        if (self._gesture_start is not None or self.pending_reset is not None) and not self._reset_gates(now_ns):
            self._cancel_reset()

    def invalidate_stationary(self, channel: str, observation_sequence: int, now_ns: int, *, reason: str) -> bool:
        """Numerical owner retracts rest using this exact measured observation.

        This can only remove permission. Runtime acceleration evidence cannot
        leave an earlier velocity-only rest acknowledgment latched through reset.
        """
        self._time(now_ns)
        _identity(reason)
        c = self.channels.get(channel)
        if c is None or c.observation is None or c.observation.sequence != observation_sequence:
            return False
        if c.stationary:
            self._event(now_ns, "rest_invalidated", channel, reason)
        c.stationary = False
        c.stationary_since_ns = None
        self._cancel_reset()
        return True

    def mark_rest(self, channel: str, observation_sequence: int, now_ns: int, *,
                  braking_reference_complete: bool = False) -> bool:
        self._time(now_ns)
        c = self.channels[channel]
        obs = c.observation
        if (not braking_reference_complete or obs is None or observation_sequence != obs.sequence or
            self._feedback_reason(channel, now_ns) or any(t.earliest_ns < c.brake_started_ns for t in obs.field_times) or
            any(abs(v) > self.stationary_velocity for v in obs.velocity)):
            return False
        if not c.stationary or c.stationary_since_ns is None:
            c.stationary_since_ns = now_ns
        c.stationary, c.mode = True, MotionMode.HOLDING
        self._event(now_ns, "rest", channel, "observed_and_reference_rest")
        return True

    def stop(self, action_id: str, participant_id: str, session_epoch: str, now_ns: int) -> bool:
        self._time(now_ns)
        _identity(action_id)
        if not self._authority(participant_id, session_epoch) or not action_id:
            return False
        if action_id in self._actions:
            return self._actions[action_id] is None
        self.stop_generation += 1
        self.stop_latched = True
        self._cancel_reset()
        for name in self.channels:
            self._brake(name, "stop", now_ns, invalidate=True)
        self._remember(action_id, None)
        self._event(now_ns, "stop", None, "latched")
        return True

    def _reset_gates(self, now_ns: int) -> bool:
        # In the explicit Enable workflow, reset grants no motor support,
        # calibration or grab. Requiring calibration here would deadlock Stop
        # before Enable (and a fresh disarmed data session). Ordinary motion
        # still needs its separate Enable/calibration/acquisition gates.
        return bool(self.connected and (self.calibrated or self.require_enable) and self.stop_latched and self.healthy and self.focused and
                    self.clock_valid and self.sticks_neutral and self._video_reason(self.presentation, now_ns) is None and
                    all(c.stationary and c.tracked and not c.grip_pressed and self._feedback_reason(name, now_ns) is None
                        for name, c in self.channels.items()) and
                    (getattr(self,'auxiliary_rest_check',None) is None or self.auxiliary_rest_check(now_ns) is True))

    def _extend_reset_health(self, now_ns: int) -> None:
        if (self._gesture_start is None and self.pending_reset is None) or not self._reset_gates(now_ns):
            return
        capture = self.resolve_capture(self.presentation.reference)
        bounds = [self.presentation.valid_until_ns, capture.earliest_ns + self.latency_profile.video_ns,
                  capture.proof_expires_ns + 1]
        for channel in self.channels.values():
            for timestamp in channel.observation.field_times:
                bounds.extend((timestamp.earliest_ns + FEEDBACK_MAX_AGE_NS + 1, timestamp.proof_expires_ns + 1))
        self._reset_health_until_ns = min(bounds)

    def button_b(self, pressed: bool, participant_id: str, session_epoch: str, now_ns: int) -> ResetRequest | None:
        self._time(now_ns)
        if not self._authority(participant_id, session_epoch):
            return None
        rising, falling = pressed and not self._b_pressed, not pressed and self._b_pressed
        self._b_pressed = pressed
        if rising and not self.stop_latched:
            self.stop(f"B:{session_epoch}:{now_ns}", participant_id, session_epoch, now_ns)
            self._stop_press_released = False
            return None
        if not self.stop_latched:
            return None
        if self._gesture_start is not None and not self._reset_gates(now_ns):
            self._cancel_reset()
        if rising and self._stop_press_released and self._reset_gates(now_ns):
            self._gesture_start, self._gesture_generation = now_ns, self.stop_generation
            self._extend_reset_health(now_ns)
        if falling:
            if self._gesture_start is not None and now_ns-self._gesture_start >= RESET_HOLD_NS and self._gesture_generation == self.stop_generation and self._reset_gates(now_ns):
                self._reset_serial += 1
                self.pending_reset = ResetRequest(self._reset_serial, self.session_epoch, self.stop_generation,
                                                   self.config_hash, self.model_hash, self.scene_revision,
                                                   self.calibration_revision, now_ns)
                self._event(now_ns, "reset_request", None, "awaiting_ack")
            self._gesture_start = self._gesture_generation = None
            self._stop_press_released = True
        elif not pressed:
            # A fresh released sample also establishes release after an
            # explicit Stop action that did not itself press B. The wire owner
            # fences replayed/expired state before invoking this method.
            self._stop_press_released = True
        return self.pending_reset

    def acknowledge_reset(self, request: ResetRequest, now_ns: int) -> bool:
        self._time(now_ns)
        identity = (self.session_epoch, self.stop_generation, self.config_hash, self.model_hash, self.scene_revision, self.calibration_revision)
        expected = (request.session_epoch, request.stop_generation, request.config_hash, request.model_hash, request.scene_revision, request.calibration_revision)
        if request != self.pending_reset or identity != expected or self._b_pressed or not self._reset_gates(now_ns):
            return False
        self.stop_latched = False
        if self.require_enable:
            # Reset clears the latch, not permission to pursue. Keep local
            # support intact; a separate fresh Enable/calibration follows.
            self.operator_enabled = False
            self.calibrated = False
            self.calibration_revision += 1
        self._cancel_reset()
        for c in self.channels.values():
            c.generation += 1
            c.grabbed = c.acquire_edge = False
            c.latest = c.anchor = None
            c.release_required = False  # Neutral grip was continuously required.
            c.reason = "ready"
        self._event(now_ns, "reset_ack", None, "ready_without_motion")
        return True

    @property
    def blockers(self) -> dict[str, str]:
        """Current scoped readiness reasons, including when no intent is active."""
        return {name: reason for name, c in self.channels.items()
                if (reason := self._common_reason() or ("tracking_lost" if not c.tracked else None) or
                    self._feedback_reason(name, self._last_now_ns) or self._video_reason(self.presentation, self._last_now_ns))}

    @property
    def status_label(self) -> str:
        if not self.connected:
            return "Disconnected"
        if self.pending_reset is not None:
            return "Resuming"
        auxiliary_mode=self.auxiliary_motion_mode() if getattr(self,'auxiliary_motion_mode',None) is not None else 'hold'
        if any(c.mode == MotionMode.BRAKING for c in self.channels.values()) or auxiliary_mode=='braking':
            return "Stopping"
        if self.stop_latched:
            rest=all(c.stationary for c in self.channels.values()) and (getattr(self,'auxiliary_rest_check',None) is None or self.auxiliary_rest_check(self._last_now_ns))
            return "Stopped" if rest else "Stopping"
        if not self.healthy:
            fence = self._rejoin_health_fence
            if fence is not None and self.rejoin_health_fence_matches(fence[0]):
                try:
                    if fence[0]._health_status_valid():
                        return "Holding"
                except Exception:
                    pass
            return "Fault"
        if not self.focused or not self.clock_valid:
            return "Holding"
        if any(c.mode == MotionMode.ACTIVE for c in self.channels.values()) or auxiliary_mode=='pursuit':
            return "Active"
        if self.calibrated:
            if self.blockers:
                return "Holding"
            return "Ready" if not any(c.grabbed for c in self.channels.values()) else "Holding"
        return "Holding"
