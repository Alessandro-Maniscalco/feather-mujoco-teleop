"""Attach to an existing SDK owner, never construct or enable a FeatherRobot.

The owner must supply its shared telemetry/command lock, observed status, exact
trajectory validation/expiry hook and accepted bounded stop. This module does
not turn a profile or a metadata probe into permission to control hardware.
All clocks here are robot-local monotonic seconds, not Internet timestamps.
"""
from __future__ import annotations

import hashlib
import inspect
import json
import math
import threading
import time
from dataclasses import dataclass
from types import MappingProxyType
from typing import Callable, Mapping

from .site_contract import FeedbackFrame, FeedbackGate, SiteProfile, measured_sample, number
from .runtime_diagnostics import emit


def digest(value) -> str:
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False,
                                    separators=(",", ":")).encode()).hexdigest()


@dataclass(frozen=True)
class ClockMapping:
    """Site-qualified source unit/epoch conversion; no implicit wall-clock guess."""
    seconds_per_unit: float
    offset_s: float
    uncertainty_s: float

    def __post_init__(self):
        for name in ("seconds_per_unit", "offset_s", "uncertainty_s"):
            object.__setattr__(self, name, number(getattr(self, name)))
        if self.seconds_per_unit <= 0 or self.uncertainty_s < 0:
            raise ValueError("Invalid source clock mapping")

    def convert(self, stamp):
        return number(number(stamp) * self.seconds_per_unit + self.offset_s)


class SDK020FeedbackReader:
    """Read documented cached telemetry under the lock also used by writers.

    motors maps exact SDK names to already-created motor objects. Parameter
    enums are supplied explicitly by the site, not inferred from enum names.
    status() returns observed enable/gravity/stop/fault/mode values while locked.
    Creating this reader has no SDK imports, discovery or lifecycle calls.
    """
    def __init__(self, profile: SiteProfile, motors: Mapping, parameters: Mapping,
                 clock: ClockMapping | Callable, shared_lock, status: Callable):
        expected = {j.motor for j in profile.joints}
        if set(motors) != expected or set(parameters) != expected:
            raise ValueError("SDK motor bindings must cover the exact site map")
        if any(set(p) != {"position", "velocity", "effort"} for p in parameters.values()):
            raise ValueError("Explicit SDK feedback parameters required")
        self.profile = profile
        self.motors = dict(motors)
        self.parameters = {k: dict(v) for k, v in parameters.items()}
        self.lock, self.status = shared_lock, status
        self._clock_provider = clock if callable(clock) else None
        self.clock = None
        with self.lock:
            self.clock = self._clock_mapping(clock if self._clock_provider is None else self._clock_provider())
        self._sequence = 0
        self._source_sequences = {k: 0 for k in expected}
        self._previous = {}

    def _clock_mapping(self, value):
        if not isinstance(value, ClockMapping):
            if inspect.iscoroutine(value):value.close()
            raise TypeError("Source clock provider must synchronously return ClockMapping")
        if value.uncertainty_s > self.profile.maximum_clock_uncertainty_s:
            raise ValueError("Source clock exceeds site uncertainty limit")
        if self.clock is not None and (value.seconds_per_unit != self.clock.seconds_per_unit or
                                       value.offset_s != self.clock.offset_s):
            raise ValueError("Source clock unit/epoch changed; require a new owner session")
        return value

    def read(self) -> FeedbackFrame:
        with self.lock:
            return self.read_locked()

    def read_locked(self) -> FeedbackFrame:
        """Owner transaction already holds lock; supports non-reentrant locks."""
        # One immutable evolving bound for the whole snapshot, obtained under
        # the same lock as clock and telemetry writers. Keep original stamps.
        mapping = self._clock_mapping(self._clock_provider() if self._clock_provider else self.clock)
        self.clock = mapping
        samples = {}
        for name, motor in self.motors.items():
            values, times = {}, {}
            for field, param in self.parameters[name].items():
                # No default=0: an absent channel is a fault, not a measurement.
                values[field] = number(motor.telemetry.get_latest_value(param))
                times[field] = mapping.convert(motor.telemetry.get_latest_timestamp(param))
            signature = tuple((field, values[field], times[field]) for field in sorted(values))
            if self._previous.get(name) != signature:
                self._source_sequences[name] += 1
            self._previous[name] = signature
            samples[name] = measured_sample(values["position"], values["velocity"],
                                            values["effort"], times, self._source_sequences[name])
        observed = self.status()
        # Copy everything before releasing the actual writer-shared lock.
        modes = MappingProxyType(dict(observed["control_modes"]))
        faults = observed["faults"]
        if type(faults) is not tuple:
            raise ValueError("Fault observations must be a tuple")
        self._sequence += 1
        return FeedbackFrame(self._sequence, "robot-monotonic", mapping.uncertainty_s,
                             observed["enabled"], observed["gravity_enabled"],
                             observed["physical_stop"], faults,
                             MappingProxyType(samples), modes, "shared_lock_snapshot")


@dataclass(frozen=True)
class ExecutionLimits:
    """Explicit site budgets, capped by the existing simulation policy ceilings."""
    input_gap_s: float
    stopping_s: float
    wrist_travel_m: float
    wrist_rotation_rad: float
    poll_s: float

    def __post_init__(self):
        ceilings = dict(input_gap_s=.075, stopping_s=.175, wrist_travel_m=.020,
                        wrist_rotation_rad=math.radians(5), poll_s=.010)
        for name, ceiling in ceilings.items():
            value = number(getattr(self, name))
            if not 0 < value <= ceiling:
                raise ValueError("Invalid or relaxed execution budget: " + name)
            object.__setattr__(self, name, value)


@dataclass(frozen=True)
class ValidatedSegment:
    """Receipt from the owner's exact SDK-path validator and local expiry hook.

    This is a software contract, not a physical safety certificate. The site
    must implement prepare() against the same planner/state/timebase that
    set_targets executes, including swept collisions, uncertainty and braking.
    prepare() installs expiry independently of this application's Python thread.
    """
    parameters_sha256: str
    feedback_sequence: int
    sdk_source_sha256: str
    deadline_s: float
    stopping_s: float
    wrist_travel_m: float
    wrist_rotation_rad: float


class SDK020JointBridge:
    """Robot-local joint boundary for an already-running, qualified SDK owner.

    prepare(parameters, feedback, deadline, limits) and bounded_stop(reason) are
    supplied by that owner. There is deliberately no fallback to freeze,
    disable, home or a second independent Ruckig planner. The default network
    SDK gateway remains unavailable until its Cartesian/camera binding exists.
    """
    def __init__(self, reader: SDK020FeedbackReader, arms_system, *, sdk_version: str,
                 sdk_source_sha256: str, limits: ExecutionLimits, prepare: Callable,
                 bounded_stop: Callable, clock: Callable = time.monotonic):
        if sdk_version != "0.2.0":
            raise ValueError("Require actual SDK 0.2.0")
        if len(sdk_source_sha256) != 64 or any(c not in "0123456789abcdef" for c in sdk_source_sha256):
            raise ValueError("Require actual SDK source fingerprint")
        self.reader, self.arms = reader, arms_system
        self.sdk_source_sha256, self.limits = sdk_source_sha256, limits
        self.prepare, self.bounded_stop, self.clock = prepare, bounded_stop, clock
        self.gate = FeedbackGate(reader.profile)
        self._mutex = threading.RLock()
        self._session = None
        self._sequence = -1
        self._active = False
        self._last_input = self._deadline = 0.
        self._fault = None
        self._closed = False
        self._stop_event = threading.Event()
        self._thread = None
        self.events = []
        self.diagnostics = None

    def _event(self, kind, **fields):
        try:stamp = number(self.clock())
        except Exception:
            stamp = time.monotonic()
            fields['diagnostic_clock_fallback'] = True
        self.events.append(dict(kind=kind, monotonic_s=stamp, **fields))
        emit(self,'sdk_'+kind,fields.get('sequence',self._sequence),robot_time_s=stamp,
             operator_session=self._session,**fields)
        # Bounded diagnostics. The deployment logger may consume these snapshots.
        if len(self.events) > 256:
            del self.events[:-256]

    def bind_session(self, session: str):
        with self._mutex:
            if self._closed or not isinstance(session, str) or not session:
                raise ValueError("Invalid or closed session")
            self._stop("session_change")
            if self._fault is not None:
                raise RuntimeError("Fault latch requires site inspection, not session reset")
            self._session, self._sequence = session, -1

    def start_watchdog(self):
        with self._mutex:
            if self._closed:
                raise RuntimeError("Bridge closed")
            if self._thread is not None:
                return
            self._thread = threading.Thread(target=self._watchdog, name="sdk020-feedback-watchdog", daemon=True)
            self._thread.start()

    def _watchdog(self):
        while not self._stop_event.wait(self.limits.poll_s):
            self.tick()

    def observe(self):
        return self._observe_snapshot(None)[0]

    def observe_model(self, observer):
        """Capture non-arm model fields inside the same telemetry transaction.

        observer(frame) must only read cached, source-timed fields while the
        actual writer-shared lock is held. It must not perform I/O or actuate.
        """
        if not callable(observer):
            raise TypeError("A coherent model observation callback is required")
        return self._observe_snapshot(observer)

    def _observe_snapshot(self, observer):
        with self._mutex:
            try:
                with self.reader.lock:
                    measured = self.gate.observe(self.reader.read_locked(), number(self.clock()))
                    model = observer(self.gate.frame) if observer is not None else None
                    if inspect.isawaitable(model):
                        if inspect.iscoroutine(model):model.close()
                        raise TypeError("Model observation must complete synchronously")
                ready = self.gate.motion_ready(number(self.clock())) if self._active else True
            except Exception as exc:
                self.gate.rejected = True
                self._event("feedback_rejected", error=type(exc).__name__)
                self._stop("feedback_rejected")
                raise
            if self._active and not ready:
                self._stop("feedback_inhibited")
            self._event("feedback_observed", sequence=self.gate.last_sequence,
                        age_upper_s=max(v['age_upper_s'] for v in measured.values()))
            if self.diagnostics is not None:
                emit(self,'joint_feedback',self.gate.last_sequence,
                     clock_uncertainty_s=self.gate.frame.uncertainty_s,
                     enabled=self.gate.frame.enabled,gravity_enabled=self.gate.frame.gravity_enabled,
                     physical_stop=self.gate.frame.physical_stop,faults=list(self.gate.frame.faults),
                     joints={name:dict(position=s.position,velocity=s.velocity,effort=s.effort,
                                      observed_s=s.observed_s,field_times=dict(s.field_times or {}))
                             for name,s in self.gate.frame.samples.items()})
            return measured, model

    def tick(self):
        with self._mutex:
            if self._closed:
                return
            try:
                self.observe()
                now = number(self.clock())
                if self._active and (now >= self._deadline or now - self._last_input >= self.limits.input_gap_s):
                    self._stop("source_expiry" if now >= self._deadline else "input_gap")
            except Exception:
                # A deadline-clock failure can occur after observe() succeeded.
                # Inhibit and request the owner stop in that phase as well.
                self.gate.rejected = True
                try:
                    self._stop("watchdog_failed")
                except Exception:
                    # _stop records/latches failure; keep the watchdog alive.
                    pass
                return

    def submit(self, session: str, sequence: int, positions: Mapping, source_deadline_s: float, *, speed_scale=1.):
        """Only an admitted robot-local Cartesian planner may call this method.

        A deadline is conservative source expiry from the existing clock/lease
        ingress, never a fresh deadline manufactured for a delayed remote packet.
        """
        with self._mutex:
            if self._closed or self._fault is not None:
                raise RuntimeError("Bridge closed or fault latched")
            if self._thread is None or not self._thread.is_alive():
                raise RuntimeError("Feedback/watchdog must run before targets")
            if session != self._session or self._session is None:
                raise ValueError("Wrong operator session")
            if type(sequence) is not int or sequence <= self._sequence:
                raise ValueError("Old command sequence")
            # Consume a newer command before validation: bad input cannot be replayed later.
            self._sequence = sequence
            try:
                with self.reader.lock:
                    now = number(self.clock())
                    deadline = number(source_deadline_s)
                    if not now < deadline <= now + .250:
                        raise ValueError("Expired or excessive source deadline")
                    self.gate.observe(self.reader.read_locked(), now)
                    plan = self.gate.sdk_target_plan(dict(positions), now)
                    scale = number(speed_scale)
                    if not 0 < scale <= 1.:
                        raise ValueError("Invalid owner velocity restriction")
                    parameters = {key: {} for key in plan["arms"]["left"]}
                    for arm in plan["arms"].values():
                        for key, values in arm.items():
                            parameters[key].update(values)
                    parameters["max_velocities"] = {name:value*scale for name,value in parameters["max_velocities"].items()}
                    original = digest(parameters)
                    validation_started = time.perf_counter_ns()
                    receipt = self.prepare(parameters, self.gate.frame, deadline, self.limits)
                    if inspect.isawaitable(receipt):
                        if inspect.iscoroutine(receipt):receipt.close()
                        raise TypeError("Owner validation must complete synchronously")
                    validation_ns = time.perf_counter_ns() - validation_started
                    if digest(parameters) != original:
                        raise ValueError("Owner changed validated SDK parameters")
                    if not isinstance(receipt, ValidatedSegment) or (
                        receipt.parameters_sha256 != original or
                        receipt.feedback_sequence != self.gate.last_sequence or
                        receipt.sdk_source_sha256 != self.sdk_source_sha256):
                        raise ValueError("SDK validation receipt does not match command/state/build")
                    if not number(self.clock()) < number(receipt.deadline_s) <= deadline:
                        raise ValueError("Validation exhausted source deadline")
                    for value, ceiling in ((receipt.stopping_s, self.limits.stopping_s),
                                           (receipt.wrist_travel_m, self.limits.wrist_travel_m),
                                           (receipt.wrist_rotation_rad, self.limits.wrist_rotation_rad)):
                        if not 0 <= number(value) <= ceiling:
                            raise ValueError("Validated SDK segment exceeds finite motion budget")
                    if number(self.clock()) + receipt.stopping_s > receipt.deadline_s:
                        raise ValueError("Insufficient remaining expiry budget for validated braking")
                    if not self.gate.motion_ready(self.clock()):
                        raise ValueError("Feedback expired during trajectory validation")
                    # Mark potential actuation BEFORE the call, which may fail after a partial write.
                    self._active = True
                    self._deadline, self._last_input = receipt.deadline_s, now
                    write_started = time.perf_counter_ns()
                    result = self.arms.set_targets(**parameters)
                    if result is not None:
                        if inspect.iscoroutine(result):result.close()
                        raise TypeError("SDK 0.2.0 set_targets must complete synchronously and return None")
                    self._event("target_submitted", sequence=sequence, feedback_sequence=self.gate.last_sequence,
                                deadline_s=receipt.deadline_s, parameters_sha256=original,
                                parameters=parameters,
                                validation_ns=validation_ns, sdk_write_ns=time.perf_counter_ns()-write_started,
                                feedback_age_upper_s=max(number(self.clock())-s.observed_s+self.gate.frame.uncertainty_s
                                                         for s in self.gate.samples.values()))
            except Exception:
                self._stop("command_rejected_or_write_failed")
                raise

    def _stop(self, reason):
        if not self._active:
            return
        self._active = False
        try:
            with self.reader.lock:
                result = self.bounded_stop(reason)
                if inspect.isawaitable(result):
                    if inspect.iscoroutine(result):result.close()
                    raise TypeError("Bounded stop must be a synchronous owner request")
            self._event("stop_requested", reason=reason)
        except Exception as exc:
            self._fault = "bounded_stop_failed"
            self._event("stop_failed", reason=reason, error=type(exc).__name__)
            raise RuntimeError("Bounded stop failed; physical outcome unknown") from exc

    def stop(self, reason="operator_stop"):
        with self._mutex:
            self._stop(reason)

    def state(self):
        with self._mutex:
            now = number(self.clock())
            return dict(scope="SDK joint adapter, physical acceptance not established", sdk_version="0.2.0",
                        session=self._session, last_sequence=self._sequence,
                        feedback_sequence=self.gate.last_sequence, active=self._active,
                        motion_ready=self.gate.motion_ready(now) and self._fault is None and not self._closed,
                        fault=self._fault, joints={j.name: dict(position_rad=j.from_motor(s.position),
                            velocity_rad_s=j.sign*s.velocity, effort_nm=j.sign*s.effort,
                            observed_s=s.observed_s, age_upper_s=max(0., now-s.observed_s+self.gate.frame.uncertainty_s))
                            for j in self.reader.profile.joints if (s := self.gate.samples.get(j.motor)) is not None})

    def close(self):
        try:
            with self._mutex:
                self._stop("application_shutdown")
        finally:
            with self._mutex:
                self._closed = True
                self._stop_event.set()
            if self._thread and self._thread is not threading.current_thread():
                self._thread.join(timeout=1.)
