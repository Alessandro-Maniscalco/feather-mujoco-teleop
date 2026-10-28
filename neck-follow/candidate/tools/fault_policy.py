"""Qualification-only faults against exact owned process identities.

The timer never owns actuator authority. It signals one pidfd opened for the
selected owned child. Commands and receipts use bounded nonblocking slots.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
from collections import deque
import gc
import multiprocessing as mp
from multiprocessing.reduction import DupFd
import os
from queue import Empty
import signal
import select
import resource
import time

import numpy as np

from teleop_v2.shared_slot import LatestSharedSlot, SharedFlag

SIDES = ("left", "right")
MODES = {"hold": 0, "pursuit": 1, "braking": 2}
WORKER_DEATH_BOUND_NS = 100_000_000
WORKER_DEATH_POLICY = "worker_physical_cleanup_100ms_v1"


def worker_death_receipt_valid(receipt):
    """Current physical-cleanup proof; historical20ms receipts stay historical."""
    if (type(receipt) is not dict or receipt.get("kind") != "worker-death"
            or receipt.get("phase") != "complete"
            or receipt.get("death_bound_policy") != WORKER_DEATH_POLICY
            or type(receipt.get("death_bound_ns")) is not int
            or receipt["death_bound_ns"] != WORKER_DEATH_BOUND_NS
            or receipt.get("death_observed_within_bound") is not True
            or receipt.get("death_observation_cancelled") is not False
            or receipt.get("death_pidfd_poll_invalid") is not False):
        return False
    stamps = [receipt.get(name) for name in
              ("signal_before_ns", "signal_after_ns", "death_observed_ns", "death_poll_return_ns")]
    if not all(type(value) is int for value in stamps):
        return False
    before, after, observed, returned = stamps
    return 0 <= before <= after <= observed == returned and observed-before <= WORKER_DEATH_BOUND_NS


@dataclass(frozen=True)
class FaultSchedule:
    kind: str
    channel: str = "left"
    duration_ms: int = 500
    eligible_after_s: float = 1.
    eligibility_deadline_s: float = 2.5

    def __post_init__(self):
        if self.kind not in ("worker-stall", "worker-death", "transport-stall", "transport-death") or self.channel not in SIDES:
            raise ValueError("unsupported_qualification_fault")
        if type(self.duration_ms) is not int or self.duration_ms not in (5, 20, 100, 500):
            raise ValueError("unqualified_fault_duration")
        if self.kind == "transport-stall" and self.duration_ms != 500:
            raise ValueError("transport_stall_requires_declared_500ms_health_loss")
        if not 0 <= self.eligible_after_s < self.eligibility_deadline_s <= 3:
            raise ValueError("invalid_fault_window")


def _process_state(pid):
    try:
        # The pidfd is the signal identity; this bounded read only observes state.
        with open(f"/proc/{pid}/stat", "r") as stream:
            return stream.read(4096).rsplit(")", 1)[1].split()[0]
    except (OSError, IndexError):
        return None


def _death_progress(receipt, progress, prefix=""):
    if progress is None:
        return
    try: receipt[prefix+"progress_after_death"] = progress.get_nowait()
    except Empty: receipt[prefix+"progress_after_death"] = None
    # Only call after this exact pidfd becomes readable. An interrupted final
    # publication stays ambiguous even after the producer has exited.
    version, acknowledged = progress._load(0), progress._load(16)
    receipt[prefix+"progress_version_after_death"] = version
    receipt[prefix+"progress_acknowledged_version"] = acknowledged
    receipt[prefix+"progress_complete"] = version > 0 and version % 2 == 0 and version == acknowledged


def _observe_owned_death(descriptor, receipt, receipts, stop, owner_pid, progress):
    """Observe worker cleanup within100ms; transport retains its20ms policy.

    poll can return late after scheduler delay. Its truth value alone cannot
    establish the elapsed bound. A later readable pidfd never upgrades failure.
    Worker polling checks cancellation between at-most10ms requested waits.
    """
    worker = receipt.get("kind") == "worker-death"
    if not worker and receipt.get("kind") != "transport-death":
        raise ValueError("exact_owned_death_kind_required")
    waiter = select.poll(); waiter.register(descriptor, select.POLLIN)
    def readable(events):
        return any(fd == descriptor and flags & select.POLLIN
                   and not flags & (select.POLLERR | select.POLLNVAL) for fd, flags in events)
    def invalid(events):
        return any(fd != descriptor or flags & (select.POLLERR | select.POLLNVAL) for fd, flags in events)
    cancelled = False
    if worker:
        receipt.update(death_bound_policy=WORKER_DEATH_POLICY, death_bound_ns=WORKER_DEATH_BOUND_NS)
        deadline = receipt["signal_before_ns"] + WORKER_DEATH_BOUND_NS
        while True:
            cancelled = stop.is_set() or os.getppid() != owner_pid
            if cancelled:
                events = []
                observed_ns = time.monotonic_ns()
                break
            remaining_ms = max(0, (deadline-time.monotonic_ns()+999_999)//1_000_000)
            events = waiter.poll(min(10, remaining_ms))
            observed_ns = time.monotonic_ns()
            cancelled = stop.is_set() or os.getppid() != owner_pid
            if events or observed_ns >= deadline or cancelled:
                break
        receipt["death_poll_return_ns"] = observed_ns
        receipt["death_observation_cancelled"] = cancelled
    else:
        events = waiter.poll(20)
        observed_ns = time.monotonic_ns()
        receipt["death_poll20_return_ns"] = observed_ns
    failed_descriptor = invalid(events)
    available = readable(events) and not failed_descriptor
    receipt["death_pidfd_poll_invalid"] = failed_descriptor
    bound_ns = WORKER_DEATH_BOUND_NS if worker else 20_000_000
    within = available and not cancelled and 0 <= observed_ns-receipt["signal_before_ns"] <= bound_ns
    receipt["death_observed_within_bound" if worker else "death_observed_within_20ms"] = within
    if within:
        receipt["death_observed_ns"] = observed_ns
        _death_progress(receipt, progress)
        return
    error = "owned_death_observation_cancelled" if cancelled else (
        "owned_death_not_observed_100ms" if worker else "owned_death_not_observed_20ms")
    receipt.update(phase="error", error="RuntimeError:"+error)
    # Publish the failed deadline immediately. The later receipt keeps phase
    # error and uses distinct field names which the acceptance oracle ignores.
    deadline = receipt["signal_before_ns"] + 1_000_000_000
    receipt["late_diagnostic_deadline_ns"] = deadline
    receipts.put_nowait(dict(receipt))
    while not available and not failed_descriptor and time.monotonic_ns() < deadline:
        if stop.is_set() or os.getppid() != owner_pid:
            break
        remaining_ms = max(1, (deadline-time.monotonic_ns()+999_999)//1_000_000)
        events = waiter.poll(min(10, remaining_ms))
        failed_descriptor = invalid(events)
        available = readable(events) and not failed_descriptor
        observed_ns = time.monotonic_ns()
    receipt["late_pidfd_poll_invalid"] = failed_descriptor
    receipt["late_pidfd_readable"] = available
    receipt["late_diagnostic_finished_ns"] = time.monotonic_ns()
    receipt["late_diagnostic_overrun_ns"] = max(0, receipt["late_diagnostic_finished_ns"]-deadline)
    receipt["late_diagnostic_budget_scope"] = "Requested polling budget; OS scheduling can delay completion"
    receipt["late_diagnostic_cancelled"] = stop.is_set() or os.getppid() != owner_pid
    if available:
        receipt["late_death_observed_ns"] = observed_ns
        _death_progress(receipt, progress, "late_")


def _timer(fd_transfer, pid, commands, receipts, ready, stop, owner_pid, progress=None):
    descriptor = fd_transfer.detach()
    suspended = False
    gc_events = deque(maxlen=16)
    def gc_observer(phase, info):
        gc_events.append((time.monotonic_ns(), phase, info["generation"]))
    gc.callbacks.append(gc_observer)
    try:
        ready.set()
        while not stop.is_set() and os.getppid() == owner_pid:
            try:
                command = commands.get(timeout=.002)
            except Empty:
                continue
            receipt = {"kind": command["kind"], "pid": pid,
                       "command_received_ns": time.monotonic_ns()}
            try:
                if os.getppid() != owner_pid:
                    break
                usage_before = resource.getrusage(resource.RUSAGE_THREAD)
                cpu_before = time.thread_time_ns()
                gc_events.clear()
                first_signal = signal.SIGSTOP if command["kind"] in ("worker-stall", "transport-stall") else signal.SIGKILL
                if progress is not None:
                    try: receipt["progress_before_signal"] = progress.get_nowait()
                    except Empty: receipt["progress_before_signal"] = None
                receipt["signal_before_ns"] = time.monotonic_ns()
                signal.pidfd_send_signal(descriptor, first_signal)
                receipt["signal_after_ns"] = time.monotonic_ns()
                if first_signal == signal.SIGSTOP:
                    suspended = True
                    confirm_end = time.monotonic_ns()+20_000_000
                    stop_observation_attempts = 0
                    while _process_state(pid) not in ("T", "t"):
                        stop_observation_attempts += 1
                        if time.monotonic_ns() >= confirm_end:
                            raise RuntimeError("stop_not_observed_20ms")
                        time.sleep(.0001)
                    receipt["stopped_observed_ns"] = time.monotonic_ns()
                    receipt["stop_observation_attempts"] = stop_observation_attempts
                    receipts.put_nowait(dict(receipt, phase="injected"))
                    receipt["injected_receipt_published_ns"] = time.monotonic_ns()
                    deadline = receipt["stopped_observed_ns"] + command["duration_ms"]*1_000_000
                    sleep_calls = 0
                    while not stop.is_set() and os.getppid() == owner_pid and time.monotonic_ns() < deadline:
                        sleep_calls += 1
                        time.sleep(min(.002, max(0., (deadline-time.monotonic_ns())/1e9)))
                    receipt["resume_before_ns"] = time.monotonic_ns()
                    signal.pidfd_send_signal(descriptor, signal.SIGCONT)
                    receipt["resume_after_ns"] = time.monotonic_ns()
                    suspended = False
                    receipt["duration_lower_bound_ns"] = receipt["resume_before_ns"]-receipt["stopped_observed_ns"]
                    receipt["duration_upper_bound_ns"] = receipt["resume_after_ns"]-receipt["signal_before_ns"]
                    receipt["sleep_calls"] = sleep_calls
                    receipt["released_for_close"] = stop.is_set() or os.getppid() != owner_pid
                else:
                    _observe_owned_death(descriptor, receipt, receipts, stop, owner_pid, progress)
                usage_after = resource.getrusage(resource.RUSAGE_THREAD)
                receipt["critical_thread_cpu_ns"] = time.thread_time_ns()-cpu_before
                receipt["critical_voluntary_context_switches"] = usage_after.ru_nvcsw-usage_before.ru_nvcsw
                receipt["critical_involuntary_context_switches"] = usage_after.ru_nivcsw-usage_before.ru_nivcsw
                receipt["critical_gc_events"] = list(gc_events)
                receipt.setdefault("phase", "complete")
                receipts.put_nowait(receipt)
            except Exception as error:
                receipts.put_nowait(dict(receipt, phase="error", error=type(error).__name__+":"+str(error)))
            break
    finally:
        gc.callbacks.remove(gc_observer)
        if suspended:
            try:
                signal.pidfd_send_signal(descriptor, signal.SIGCONT)
            except ProcessLookupError:
                pass
        os.close(descriptor)


class OwnedFault:
    def __init__(self, schedule, runtime, route=None):
        from teleop_v2.lifetime import ensure_owned_scope, register_owned_child
        ensure_owned_scope()
        self.schedule = schedule
        if schedule.kind.startswith("transport-"):
            if route is None or route.transport is None:
                raise ValueError("owned_native_route_required_for_transport_fault")
            self.target = route.transport.process
        else:
            self.target = runtime.workers[schedule.channel].process
        if getattr(self.target, "_parent_pid", None) != os.getpid() or not self.target.is_alive():
            raise ValueError("fault_target_is_not_live_owned_child")
        self.pid = self.target.pid
        self.pidfd = os.pidfd_open(self.pid)
        self.commands = LatestSharedSlot(capacity=4096)
        self.receipts = LatestSharedSlot(capacity=8192)
        self.ready, self.stop = SharedFlag(), SharedFlag()
        self.process = mp.get_context("spawn").Process(target=_timer,
            args=(DupFd(self.pidfd), self.pid, self.commands, self.receipts, self.ready, self.stop, os.getpid(),
                  runtime.workers[schedule.channel].progress if schedule.kind == "worker-death" else None),
            name="teleop-v2-qualification-fault-timer")
        self.process.start()
        register_owned_child(self.process, "qualification-fault-timer")
        self.events = []
        self.arm = None
        self.receipt = None
        self.closed = False
        self.eligibility_expired = False
        if not self.ready.wait(5):
            self.close()
            raise TimeoutError("fault_timer_startup_5s")

    def advance(self, now_ns, elapsed_s, runtime, route=None):
        try:
            receipt = self.receipts.get_nowait()
        except Empty:
            receipt = None
        if receipt is not None:
            self.receipt = receipt
            self.events.append(receipt)
        if self.arm is not None or self.eligibility_expired or elapsed_s < self.schedule.eligible_after_s:
            return
        if elapsed_s > self.schedule.eligibility_deadline_s:
            self.eligibility_expired = True
            return
        if self.schedule.kind.startswith("transport-") and (route is None or route.health_fault is not None):
            return
        observation = runtime.last_observation
        moving = {side: runtime.references[side].mode == "pursuit"
                  and float(np.max(np.abs(observation.arm_velocity[slice(i*7, (i+1)*7)]))) >= .001
                  and runtime.stats["arm_commits"][side] >= 3
                  for i, side in enumerate(SIDES)}
        if not all(moving.values()):
            return
        self.arm = {"kind": "armed", "time_ns": now_ns, "elapsed_s": elapsed_s,
            "pid": self.pid, "sample_ns": observation.sample_ns, "moving": moving,
            "position": observation.arm_position.tolist(), "velocity": observation.arm_velocity.tolist(),
            "acceleration": observation.arm_acceleration.tolist(),
            "commits": dict(runtime.stats["arm_commits"]),
            "source_ns": {c: runtime.committed_sources[c].original for c in SIDES},
            "deadline_ns": {c: runtime.references[c].deadline_ns for c in SIDES},
            "pending": {c: p.identity for c, p in runtime.pending.items()}}
        self.events.append(self.arm)
        self.commands.put_nowait(asdict(self.schedule))

    def close(self):
        if self.closed:
            return self.cleanup
        self.stop.set()
        self.process.join(.1)
        forced = self.process.is_alive()
        if forced:
            self.process.kill()
            self.process.join(.2)
        # This exact pidfd still names only our target if its PID was recycled.
        if self.schedule.kind in ("worker-stall", "transport-stall"):
            try:
                signal.pidfd_send_signal(self.pidfd, signal.SIGCONT)
            except ProcessLookupError:
                pass
        try:
            receipt = self.receipts.get_nowait()
        except Empty:
            receipt = None
        if receipt is not None:
            self.receipt = receipt
            self.events.append(receipt)
        os.close(self.pidfd)
        for slot in (self.commands, self.receipts):
            slot.close()
        self.cleanup = {"exit_code": self.process.exitcode, "forced": forced,
                        "alive": self.process.is_alive(), "target_pid": self.pid, "timer_pid": self.process.pid}
        self.closed = True
        return self.cleanup


class SubstepTrace:
    """Fixed preallocated actual plant samples, captured before unchanged guards.

    The wrapper records the exact reference and authority used for plant.step.
    The runtime immediately applies all existing measured/scene guards after it
    returns. It neither edits the observation nor grants authority.
    """
    def __init__(self, runtime, capacity):
        if type(capacity) is not int or not 1 <= capacity <= 31_000:
            raise ValueError("invalid_substep_trace_capacity")
        self.runtime, self.capacity = runtime, capacity
        self.count = self.drops = 0
        self.enabled = False
        self.times = np.empty((capacity, 2), dtype=np.int64)
        self.authority = np.empty((capacity, 2, 5), dtype=np.int64)
        self.measured = np.empty((capacity, 5, 14), dtype=np.float64)
        self.reference = np.empty((capacity, 3, 14), dtype=np.float64)
        self.pursuit_budget = (np.empty((capacity,2),dtype=np.int64) if
            getattr(runtime,'reference_horizon_policy',None) == 'source_and_simulation_budget_v2' else None)
        self.original_step = runtime.plant.step
        runtime.plant.step = self.step

    def step(self, reference):
        observation = self.original_step(reference)
        if not self.enabled:
            return observation
        if self.count == self.capacity:
            self.drops += 1
            return observation
        n = self.count
        self.times[n] = (observation.sample_ns, round(observation.simulation_time_s*1e9))
        self.measured[n, 0] = observation.arm_position
        self.measured[n, 1] = observation.arm_velocity
        self.measured[n, 2] = observation.arm_acceleration
        self.measured[n, 3] = observation.arm_effort
        self.measured[n, 4] = observation.actuator_force[self.runtime.model.actuator_ids]
        for i, side in enumerate(SIDES):
            executor = self.runtime.references[side]
            if self.pursuit_budget is not None:
                self.pursuit_budget[n,i] = -1 if executor.pursuit_budget_ns is None else executor.pursuit_budget_ns
            source = self.runtime.committed_sources[side]
            self.authority[n, i] = (MODES[executor.mode], executor.deadline_ns,
                -1 if source is None else source.earliest_ns,
                -1 if source is None else source.original,
                self.runtime.stats["arm_commits"][side])
            self.reference[n, 0, i*7:(i+1)*7] = executor.state.position
            self.reference[n, 1, i*7:(i+1)*7] = executor.state.velocity
            self.reference[n, 2, i*7:(i+1)*7] = executor.state.acceleration
        self.count += 1
        return observation

    def save(self, path):
        n = self.count
        extra = {} if self.pursuit_budget is None else {'pursuit_budget_ns':self.pursuit_budget[:n]}
        np.savez_compressed(path, times=self.times[:n], authority=self.authority[:n],
                            measured=self.measured[:n], reference=self.reference[:n],**extra)
        return {"samples": n, "drops": self.drops, "capacity": self.capacity,
            "times": ["actual_sample_ns", "simulation_time_ns"],
            "authority": ["mode_hold0_pursuit1_braking2", "pursuit_deadline_ns", "source_earliest_ns", "source_original_ns", "arm_commits"],
            "measured": ["position", "velocity", "acceleration", "joint_effort", "actuator_force"],
            "reference": ["position", "velocity", "acceleration"],
            "scope": "Actual result of each2ms MuJoCo plant.step, prior to the runtime's unchanged measured guards"}


def substep_safety_oracle(trace, profile):
    """Independent numerical guards shared by worker and transport faults."""
    n = trace.count
    if n < 2:
        return {"all_substep_safety_nonvacuous":False}, {}
    time_ns = trace.times[:n, 0]
    authority, measured, reference = trace.authority[:n], trace.measured[:n], trace.reference[:n]
    pursuing = authority[:, :, 0] == 1
    ages = time_ns[:, None]-authority[:, :, 2]
    checks = {"all_substep_pursuit_sources_fresh":bool(np.any(pursuing) and np.all((ages[pursuing] >= 0) & (ages[pursuing] < 200_000_000))),
        "all_substep_tracking_bounded":bool(np.max(np.abs(measured[:, 0]-reference[:, 0])) <= profile["tracking_error_rad"]),
        "all_substep_values_finite":bool(np.isfinite(measured).all() and np.isfinite(reference).all())}
    evidence = {}
    joint_limits = profile["joints"]
    lower = np.asarray([j["lower_rad"] for j in joint_limits])+profile["joint_reserve_rad"]
    upper = np.asarray([j["upper_rad"] for j in joint_limits])-profile["joint_reserve_rad"]
    checks["all_substep_joint_reserves"] = bool(np.all(measured[:,0]>=lower) and np.all(measured[:,0]<=upper))
    for name,index,field in (("velocity",1,"velocity_rad_s"),("acceleration",2,"acceleration_rad_s2"),("joint_effort",3,"effort_nm")):
        cap = np.asarray([j[field] for j in joint_limits])
        checks["all_substep_"+name+"_bounded"] = bool(np.all(np.abs(measured[:,index])<=cap+1e-8))
        evidence["measured_peak_"+name] = float(np.max(np.abs(measured[:,index])))
    jerk = np.diff(measured[:,2],axis=0)/profile["physics_period_s"]
    checks["all_substep_jerk_bounded"] = bool(len(jerk) and np.all(np.abs(jerk)<=np.asarray([j["jerk_rad_s3"] for j in joint_limits])+1e-8))
    evidence["measured_peak_jerk"] = float(np.max(np.abs(jerk))) if len(jerk) else None
    evidence["max_pursuit_source_age_ns"] = int(np.max(ages[pursuing])) if np.any(pursuing) else None
    return checks, evidence


def worker_fault_oracle(fault, trace, profile):
    receipt = fault.receipt or {}
    n = trace.count
    time_ns, simulated = trace.times[:n].T if n else (np.array([]), np.array([]))
    authority, measured, reference = trace.authority[:n], trace.measured[:n], trace.reference[:n]
    checks = {"fault_injected_while_moving": fault.arm is not None and receipt.get("phase") == "complete",
              "fault_timer_clean": not fault.cleanup["alive"] and not fault.cleanup["forced"] and fault.cleanup["exit_code"] == 0,
              "substep_trace_complete": n > 0 and trace.drops == 0,
              "substep_simulation_period_2ms": n > 1 and bool(np.all(np.diff(simulated) == 2_000_000))}
    if fault.schedule.kind == "worker-death":
        checks["worker_physical_cleanup_within_100ms"] = worker_death_receipt_valid(receipt)
        checks["fault_injected_while_moving"] &= checks["worker_physical_cleanup_within_100ms"]
    evidence = {"schedule": asdict(fault.schedule), "arm": fault.arm, "receipt": receipt,
                "events": fault.events, "cleanup": fault.cleanup, "samples": n}
    safety_checks, safety_evidence = substep_safety_oracle(trace, profile)
    checks.update(safety_checks)
    evidence.update(safety_evidence)
    if not checks["fault_injected_while_moving"] or not n:
        checks["nonvacuous_fault_coverage"] = False
        return checks, evidence
    start = receipt["signal_after_ns"]
    end = receipt.get("resume_before_ns", int(time_ns[-1])+1)
    target = SIDES.index(fault.schedule.channel)
    other = 1-target
    active = (time_ns >= start) & (time_ns < end)
    before = np.flatnonzero(time_ns <= receipt["signal_before_ns"])
    after = np.flatnonzero(time_ns >= start)
    checks["actual_sample_moving_at_fault"] = bool(len(before) and len(after)
        and receipt["signal_before_ns"]-time_ns[before[-1]] <= 15_000_000
        and authority[before[-1], target, 0] == 1
        and np.max(np.abs(measured[before[-1], 1, target*7:(target+1)*7])) >= .001)
    if fault.schedule.kind == "worker-stall":
        requested = fault.schedule.duration_ms*1_000_000
        checks["requested_stall_duration_observed"] = (receipt["duration_lower_bound_ns"] >= requested
            and receipt["duration_upper_bound_ns"] <= requested+max(2_000_000, requested//5)
            and not receipt["released_for_close"])
    target_slice = slice(target*7, (target+1)*7)
    other_slice = slice(other*7, (other+1)*7)
    unavailable = np.flatnonzero(active)
    evidence["samples_while_worker_unavailable"] = int(len(unavailable))
    if fault.schedule.kind == "worker-death" or fault.schedule.duration_ms == 500:
        ordinary_after_expiry = active & (time_ns >= start+200_000_000) & (authority[:, target, 0] == 1)
        checks["no_target_pursuit_after_original_expiry"] = not bool(np.any(ordinary_after_expiry))
        resting = active & (authority[:, target, 0] == 0) & (np.max(np.abs(measured[:, 1, target_slice]), axis=1) <= profile["stationary_velocity_rad_s"]) & (np.max(np.abs(measured[:, 2, target_slice]), axis=1) <= profile["stationary_acceleration_rad_s2"])
        rest = np.flatnonzero(resting)
        checks["target_reaches_measured_rest_while_unavailable"] = bool(len(rest))
        checks["target_no_reacceleration_while_unavailable"] = bool(len(rest)) and bool(np.all(resting[rest[0]:][active[rest[0]:]]))
        evidence["first_measured_rest_ns"] = None if not len(rest) else int(time_ns[rest[0]])
        tail = np.flatnonzero(active & (time_ns >= start+200_000_000))
        travel = 0. if len(tail) < 2 else float(np.max(np.abs(measured[tail[-1], 0, other_slice]-measured[tail[0], 0, other_slice])))
        new_commits = 0 if len(tail) < 2 else int(authority[tail[-1], other, 4]-authority[tail[0], other, 4])
        checks["unaffected_arm_continues_while_target_unavailable"] = travel > .0001 and new_commits > 0
        evidence["unaffected_joint_travel_rad"] = travel
        evidence["unaffected_new_commits"] = new_commits
    else:
        window = np.flatnonzero((time_ns >= start) & (time_ns < start+300_000_000))
        checks["unaffected_arm_continues_through_short_stall"] = bool(len(window)>1 and
            authority[window[-1], other, 4] > authority[window[0], other, 4] and
            np.max(np.abs(measured[window[-1], 0, other_slice]-measured[window[0], 0, other_slice])) > .0001)
    evidence["limitations"] = ["Local owned-process interruption is not WAN or physical-robot evidence.",
        "The2ms arrays independently check fourteen enabled joint reserves, derivatives, effort and tracking. Unchanged runtime guards additionally enforce full-model geometry and source actuator-force caps.",
        "A5ms interruption may begin and end between two owner cycles; only the independent timer receipt establishes its duration."]
    return checks, evidence
