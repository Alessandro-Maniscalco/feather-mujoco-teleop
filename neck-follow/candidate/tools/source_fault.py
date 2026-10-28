"""Qualification-only per-arm acquisition pause on the original source clock.

The owner schedules one finite window. The independent source suppresses only
that arm's sampling; tracking, grip, ACKs, video and the peer source stay live.
No stale packet is retimestamped and no plant/authority state is modified.
"""
from dataclasses import asdict, dataclass

import numpy as np

from fault_policy import SIDES, substep_safety_oracle


@dataclass(frozen=True)
class SourcePauseSchedule:
    channel: str
    duration_ms: int
    kind: str = "source-stall"

    def __post_init__(self):
        if (self.channel not in SIDES or type(self.duration_ms) is not int
                or self.duration_ms not in (50, 100, 200, 500, 1000)
                or self.kind != "source-stall"):
            raise ValueError("declared bilateral source pause required")


class SourcePause:
    def __init__(self, schedule):
        self.schedule = schedule
        self.window = None
        self.arm = None
        self.closed = False

    def advance(self, now_ns, elapsed_s, runtime, route=None):
        if self.closed or self.window is not None or not .75 <= elapsed_s <= 2.5:
            return
        observation = runtime.last_observation
        moving = {side: runtime.references[side].mode == "pursuit"
                  and runtime.stats["arm_commits"][side] >= 3
                  and np.max(np.abs(observation.arm_velocity[i*7:(i+1)*7])) >= .001
                  for i, side in enumerate(SIDES)}
        if not all(moving.values()):
            return
        # Three 20 ms owner cycles allow the immutable configuration to reach
        # the separate source. The oracle checks actual suppression afterward.
        start = now_ns + 60_000_000
        self.window = (start, start + self.schedule.duration_ms*1_000_000)
        self.arm = {"scheduled_ns": now_ns, "sample_ns": observation.sample_ns,
                    "elapsed_s": elapsed_s, "window_ns": self.window,
                    "commits": dict(runtime.stats["arm_commits"]),
                    "velocity": observation.arm_velocity.tolist()}

    def window_for(self, side):
        return self.window if side == self.schedule.channel else None

    def close(self):
        self.closed = True
        return {"closed": True, "owned_processes": 0, "window_ns": self.window}


def source_fault_oracle(fault, trace, profile, source_receipt, *, period_ns):
    """Evaluate source evidence and independent actual 2 ms actuator samples.

    Long (500/1000 ms) cases must demonstrate measured rest before fresh
    sampling resumes. Short cases check original expiry without demanding a
    stop before that deadline. Fresh same-grab catch-up remains permitted.
    """
    n = trace.count
    checks = {"source_pause_scheduled": fault.arm is not None and fault.window is not None,
              "source_pause_trace_complete": n > 1 and trace.drops == 0,
              "source_pause_source_evidence_complete":
                  source_receipt.get("timestamps_truncated") == 0
                  and source_receipt.get("suppressed_ticks_truncated") == 0}
    evidence = {"schedule": asdict(fault.schedule), "arm": fault.arm,
                "window_ns": fault.window, "samples": n,
                "scope": "One arm's acquisition is suppressed; other source and lifecycle traffic remain live"}
    safety, safety_evidence = substep_safety_oracle(trace, profile)
    checks.update(safety)
    evidence.update(safety_evidence)
    if not checks["source_pause_scheduled"] or n < 2:
        checks["source_pause_nonvacuous"] = False
        return checks, evidence
    start, end = fault.window
    target = SIDES.index(fault.schedule.channel)
    other = 1-target
    times = trace.times[:n, 0]
    authority, measured = trace.authority[:n], trace.measured[:n]
    target_slice, other_slice = slice(target*7, (target+1)*7), slice(other*7, (other+1)*7)
    checks["source_pause_simulation_period_2ms"] = bool(np.all(np.diff(trace.times[:n, 1]) == 2_000_000))
    checks["source_pause_declared_duration"] = end-start == fault.schedule.duration_ms*1_000_000
    source = source_receipt.get("sample_times_ns", {})
    suppressed = source_receipt.get("suppressed_sampling_ticks_ns", {})
    try:
        streams = [source[c] for c in SIDES]
        omitted = suppressed[fault.schedule.channel]
        valid = all(type(values) is list and all(type(t) is int for t in values)
                    and all(a < b for a, b in zip(values, values[1:]))
                    for values in [*streams, omitted])
        if not valid:
            raise ValueError("invalid_original_source_times")
        original = np.asarray(streams[target], dtype=np.int64)
        peer = np.asarray(streams[other], dtype=np.int64)
        inside_peer = peer[(peer >= start) & (peer < end)].tolist()
        checks["source_pause_exact_suppressed_ticks"] = bool(omitted and omitted == inside_peer
            and all(start <= t < end for t in omitted)
            and suppressed[SIDES[other]] == [])
        checks["source_pause_no_selected_samples_inside_window"] = not bool(np.any((original >= start) & (original < end)))
        before_source, after_source = original[original < start], original[original >= end]
        checks["source_pause_fresh_samples_before_and_after"] = bool(len(before_source) and len(after_source)
            and 0 < start-before_source[-1] < 200_000_000
            and 0 <= after_source[0]-end < 200_000_000)
        last_source = int(before_source[-1]) if len(before_source) else None
        evidence.update(suppressed_ticks=len(omitted), peer_samples_during_pause=len(inside_peer),
                        last_original_source_before_pause_ns=last_source,
                        first_original_source_after_pause_ns=int(after_source[0]) if len(after_source) else None)
        peer_window = peer[(peer >= start-200_000_000) & (peer <= end+200_000_000)]
        checks["source_pause_peer_sampling_stays_fresh"] = bool(len(peer_window) > 1
            and peer_window[0] <= start and peer_window[-1] >= end
            and np.max(np.diff(peer_window)) < 200_000_000)
    except (KeyError, ValueError, TypeError, OverflowError) as error:
        checks["source_pause_original_source_evidence_valid"] = False
        evidence["source_evidence_error"] = type(error).__name__+":"+str(error)
        last_source = None

    before = np.flatnonzero(times <= start)
    checks["source_pause_both_arms_moving_at_start"] = bool(len(before)
        and start-times[before[-1]] <= period_ns
        and all(authority[before[-1], i, 0] == 1
                and authority[before[-1], i, 4] >= 3
                and np.max(np.abs(measured[before[-1], 1, i*7:(i+1)*7])) >= .001
                for i in range(2)))
    peer_window = np.flatnonzero((times >= start) & (times <= max(end, start+300_000_000)))
    peer_travel = (float(np.max(np.abs(measured[peer_window[-1], 0, other_slice]
                        - measured[peer_window[0], 0, other_slice]))) if len(peer_window) > 1 else 0.)
    peer_commits = (int(authority[peer_window[-1], other, 4]-authority[peer_window[0], other, 4])
                    if len(peer_window) > 1 else 0)
    checks["source_pause_unaffected_arm_continues"] = peer_travel > .0001 and peer_commits > 0
    evidence.update(unaffected_joint_travel_rad=peer_travel, unaffected_new_commits=peer_commits)
    fresh = np.flatnonzero((times >= end) & (authority[:, target, 0] == 1)
                          & (authority[:, target, 3] >= end))
    checks["source_pause_current_original_input_resumes"] = bool(len(fresh) and times[fresh[0]] <= end+1_000_000_000)
    evidence["first_resumed_pursuit_ns"] = int(times[fresh[0]]) if len(fresh) else None
    if last_source is not None:
        deadline = last_source+200_000_000
        unavailable_after_expiry = (times >= deadline) & (times < end)
        checks["source_pause_no_pursuit_after_last_original_expiry"] = not bool(np.any(
            unavailable_after_expiry & (authority[:, target, 0] == 1)))
        evidence["latest_possible_original_expiry_ns"] = deadline
        if fault.schedule.duration_ms >= 500:
            resting = ((times >= start) & (times < end) & (authority[:, target, 0] == 0)
                & (np.max(np.abs(measured[:, 1, target_slice]), axis=1) <= profile["stationary_velocity_rad_s"])
                & (np.max(np.abs(measured[:, 2, target_slice]), axis=1) <= profile["stationary_acceleration_rad_s2"]))
            rest = np.flatnonzero(resting)
            rest_ns = int(times[rest[0]]) if len(rest) else None
            bound = deadline+period_ns+round(profile["max_brake_s"]*1e9)
            checks["source_pause_measured_rest_within_declared_bound"] = rest_ns is not None and rest_ns <= bound
            checks["source_pause_no_reacceleration_before_fresh_input"] = bool(len(rest)
                and np.all(resting[rest[0]:][times[rest[0]:] < end]))
            evidence.update(first_measured_rest_ns=rest_ns, declared_rest_deadline_ns=bound,
                original_source_age_at_rest_ns=rest_ns-last_source if rest_ns is not None else None)
    return checks, evidence
