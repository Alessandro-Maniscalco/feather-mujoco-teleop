"""Bounded original-pose history, without motion authority or owner-side fitting.

The owner admits immutable inputs cheaply. A worker revalidates a frozen bounded
snapshot and fits a causal rate. A rejected history supplies zero feedforward;
it never changes the newest pose, source clock or permission deadline.
"""
from collections import deque
from dataclasses import dataclass
import math

from .domain import Intent, INPUT_LIFETIME_NS


POLICY = {
    "schema": "resolved-rate-history-regression-v1",
    "maximum_samples": 8, "maximum_span_ns": 100_000_000,
    "maximum_adjacent_gap_ns": 50_000_000, "maximum_interval_width_ns": 2_000_000,
    "source_lifetime_ns": INPUT_LIFETIME_NS,
    "linear_cap_m_s": .020, "angular_cap_rad_s": .1,
    "estimator": "Least-squares position and spatial rotation-log slopes against mapped interval midpoints",
    "coordinate_frame": "Current robot base; metres and spatial angular radians",
    "invalid_history": "Zero feedforward; original newest goal and authority remain unchanged",
}

RELATIVE_CLOCK_POLICY = 'source_original_rate_bounded_v1'

def check_clock_rate_bound(value):
    if type(value) is not int or not 0<=value<=10000:
        raise ValueError('finite_original_clock_rate_bound_required')
    return value

def relative_duration_upper_ns(delta,rate):
    if type(delta) is not int or delta<0:raise ValueError('monotonic_original_delta_required')
    check_clock_rate_bound(rate)
    denominator=1_000_000-rate
    return (delta*1_000_000+denominator-1)//denominator

def history_policy(clock_rate_bound_ppm=None):
    if clock_rate_bound_ppm is None:return dict(POLICY)
    check_clock_rate_bound(clock_rate_bound_ppm)
    return {**POLICY,'schema':RELATIVE_CLOCK_POLICY,'maximum_interval_width_ns':None,
        'clock_rate_bound_ppm':clock_rate_bound_ppm,
        'fit_clock':'Original source deltas; shared offset cancels; absolute age retains mapped bounds',
        'estimator':'Least squares against exact original-source deltas; nominal rates have bounded source-clock rate error'}


def identity(intent):
    return (intent.channel, intent.participant_id, intent.robot_id,
            intent.stamp, intent.source.clock_epoch)


def expiry(intent):
    return min(intent.source.earliest_ns + INPUT_LIFETIME_NS, intent.source.proof_expires_ns)


@dataclass(frozen=True)
class RateEstimate:
    admitted: bool
    reason: str
    linear: tuple = (0., 0., 0.)
    angular: tuple = (0., 0., 0.)
    expiry_ns: int = 0
    samples: int = 0
    saturated: bool = False


class SourceHistory:
    """At most eight original Intents plus their original owner admission time."""
    def __init__(self,*,clock_rate_bound_ppm=None):
        if clock_rate_bound_ppm is not None:check_clock_rate_bound(clock_rate_bound_ppm)
        self.clock_rate_bound_ppm=clock_rate_bound_ppm
        self.samples = deque(maxlen=POLICY["maximum_samples"])

    def reset(self):
        self.samples.clear()

    def snapshot(self):
        return tuple(self.samples)

    def observe(self, intent, now_ns):
        def reject(reason):
            self.reset()
            return reason
        if type(intent) is not Intent or type(now_ns) is not int or not 0 <= now_ns < 1 << 63:
            return reject("invalid_input")
        source = intent.source
        if not source.latest_ns <= now_ns < expiry(intent):
            return reject("source_not_fresh")
        relative=self.clock_rate_bound_ppm is not None
        if relative and source.original_ns is None:
            return reject('relative_source_timestamp_missing')
        if not relative and source.latest_ns - source.earliest_ns > POLICY["maximum_interval_width_ns"]:
            return reject("clock_interval_too_wide")
        reason = "warmup"
        if self.samples:
            previous, admitted_ns = self.samples[-1]
            if now_ns < admitted_ns:
                return reject("admission_clock_regressed")
            if identity(previous) != identity(intent):
                self.reset()
                reason = "identity_reset"
            elif intent.sequence == previous.sequence:
                if (intent.source, intent.goal) != (previous.source, previous.goal):
                    return reject("duplicate_mutation")
                return "duplicate"
            elif intent.sequence < previous.sequence:
                return reject("reordered_sequence")
            elif source.original <= previous.source.original:
                return reject("reordered_original_time")
            elif not relative and source.earliest_ns <= previous.source.latest_ns:
                return reject("overlapping_source_intervals")
            elif (relative_duration_upper_ns(source.original-previous.source.original,self.clock_rate_bound_ppm)
                    if relative else source.latest_ns-previous.source.earliest_ns)>POLICY['maximum_adjacent_gap_ns']:
                self.reset()
                reason = "history_gap_reset"
        self.samples.append((intent, now_ns))
        while len(self.samples) > 1 and (relative_duration_upper_ns(source.original-self.samples[0][0].source.original,self.clock_rate_bound_ppm)
                if relative else source.latest_ns-self.samples[0][0].source.earliest_ns)>POLICY['maximum_span_ns']:
            self.samples.popleft()
        return reason


def estimate_rate(snapshot, newest, now_ns):
    """Legacy full-Intent differential/archive fitting with original validation.

    The selected runtime worker uses history_codec.estimate_packed. This path
    remains explicit for integrity-verified historical archive comparisons.
    """
    if (type(newest) is not Intent or type(now_ns) is not int or not 0 <= now_ns < 1 << 63
            or not newest.source.latest_ns <= now_ns < expiry(newest)):
        return RateEstimate(False, "newest_not_fresh")
    zero = RateEstimate(False, "invalid_snapshot", expiry_ns=expiry(newest))
    if type(snapshot) is not tuple or not 1 <= len(snapshot) <= POLICY["maximum_samples"]:
        return zero
    history = SourceHistory()
    for entry in snapshot:
        if type(entry) is not tuple or len(entry) != 2:
            return zero
        intent, admitted_ns = entry
        if (type(intent) is not Intent or type(admitted_ns) is not int
                or admitted_ns > now_ns or identity(intent) != identity(newest)):
            return zero
        before = len(history.samples)
        reason = history.observe(intent, admitted_ns)
        if reason not in ("warmup",) or len(history.samples) != before + 1:
            return zero
    if history.snapshot() != snapshot or snapshot[-1][0] != newest:
        return zero
    if len(snapshot) == 1:
        return RateEstimate(True, "warmup", expiry_ns=expiry(newest), samples=1)
    # Imports and all linear algebra stay outside the actuator owner.
    import numpy as np
    import pinocchio as pin
    from .mapping import quaternion_matrix
    last_midpoint_twice = newest.source.earliest_ns + newest.source.latest_ns
    times = np.asarray([((intent.source.earliest_ns + intent.source.latest_ns) - last_midpoint_twice) / 2e9
                        for intent, _ in snapshot])
    times -= times.mean()
    denominator = float(times @ times)
    if not math.isfinite(denominator) or denominator <= 0:
        return zero
    positions = np.asarray([intent.goal.position for intent, _ in snapshot]) - newest.goal.position
    last_rotation = quaternion_matrix(newest.goal.orientation)
    rotations = np.asarray([pin.log3(quaternion_matrix(intent.goal.orientation) @ last_rotation.T)
                            for intent, _ in snapshot])
    linear, angular = times @ positions / denominator, times @ rotations / denominator
    saturated = False
    for value, cap in ((linear, POLICY["linear_cap_m_s"]), (angular, POLICY["angular_cap_rad_s"])):
        norm = math.hypot(*value)
        if not math.isfinite(norm):
            return zero
        if norm > cap:
            value *= cap / norm
            saturated = True
    return RateEstimate(True, "regression", tuple(map(float, linear)), tuple(map(float, angular)),
                        expiry(newest), len(snapshot), saturated)
