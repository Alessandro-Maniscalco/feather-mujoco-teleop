"""Deterministic authority/freshness regressions, not a complete G0/G1 claim."""
from dataclasses import asdict, replace
import json
import threading

import pytest

from teleop_v2.domain import (
    Candidate, FrameReference, GenerationStamp, INPUT_LIFETIME_NS, Intent, MS,
    MotionMode, Observation, PresentedFrame, SourceTime, Supervisor,
)
from teleop_v2.mapping import Pose

POSE = Pose((.4, -.2, .8), (0., 0., 0., 1.))
START = 1_000 * MS


class Rig:
    def __init__(self, **kwargs):
        self.now = START
        self.records = {}
        self.seq = {"left": 0, "right": 0}
        self.frames = 0
        self.s = Supervisor(robot_id="sim", config_hash="config", model_hash="model",
                            source_clock_epoch="xr", plant_clock_epoch="plant",
                            resolve_capture=self.records.get, **kwargs)
        assert self.s.connect("operator", "session-1", self.now, authenticated=True)
        for name in self.s.channels:
            self.s.set_tracking(name, True, self.now)
        self.refresh(self.now)
        self.rest()
        assert self.s.calibrate("operator", "session-1", self.now)
        for name in self.s.channels:
            assert self.s.grip(name, False, "operator", self.s.session_epoch, self.now)

    def time(self, t=None, *, epoch="plant", original=None, uncertainty=0, proof=None):
        t = self.now if t is None else t
        return SourceTime(epoch, t-uncertainty, t, t+10_000*MS if proof is None else proof, original)

    def refresh(self, now=None, *, channels=("left", "right"), frame=True, velocity=0., position=0.):
        self.now = self.now+MS if now is None else now
        for name in channels:
            self.seq[name] += 1
            obs = Observation(name, self.seq[name], (self.time(),)*3,
                              (position,)*2, (velocity,)*2, (0.,)*2)
            assert self.s.observe(obs, self.now)
        if frame:
            self.frames += 1
            self.ref = FrameReference("camera-1", self.frames, "stereo-profile")
            self.records[self.ref] = self.time()
            self.frame = PresentedFrame(self.ref, self.now, self.now+10_000*MS)
            assert self.s.present(self.frame, "operator", self.s.session_epoch, self.now)

    def rest(self):
        for name in self.s.channels:
            assert self.s.mark_rest(name, self.seq[name], self.now, braking_reference_complete=True)

    def acquire(self, name="left", action_id=None):
        assert self.s.grip(name, True, "operator", self.s.session_epoch, self.now)
        ack = self.s.begin_grab(name, action_id or f"grab-{name}-{self.now}", "operator", self.s.stamp(name),
                                POSE, self.seq[name], self.now, geometry_qualified=True)
        assert ack is not None
        return ack

    def intent(self, name="left", sequence=0, *, source=None, frame=None, goal=POSE):
        return Intent(name, "operator", self.s.stamp(name), sequence,
                      source or self.time(epoch="xr"), goal, frame or self.frame, robot_id="sim")

    def candidate(self, name="left", **changes):
        intent = self.s.channels[name].latest
        obs = self.s.channels[name].observation
        result = Candidate(name, self.s.stamp(name), intent.sequence,
                           intent.source.earliest_ns+INPUT_LIFETIME_NS, self.now+100*MS,
                           obs.position, obs.velocity, (0.,)*2, (.01,)*2, (.02,)*2,
                           (.03,)*2, self.s.coupled_revision)
        return replace(result, **changes)

    def active(self, name="left"):
        self.acquire(name)
        assert self.s.submit_intent(self.intent(name), self.now)
        candidate = self.candidate(name)
        assert self.s.commit(candidate, self.now, measured_acceleration=(0, 0), path_and_brake_validated=True)
        return candidate

    def stop_and_rest(self):
        self.s.button_b(True, "operator", self.s.session_epoch, self.now)
        for name in self.s.channels:
            self.s.grip(name, False, "operator", self.s.session_epoch, self.now)
        self.refresh()
        self.rest()
        self.s.button_b(False, "operator", self.s.session_epoch, self.now)
        assert self.s.status_label == "Stopped"

    def reset_gesture(self, duration_ns=2_000*MS):
        start = self.now
        self.s.button_b(True, "operator", self.s.session_epoch, start)
        # Every observation/presentation/guard advances; a later refresh must
        # not conceal a health gap during a supposedly continuous gesture.
        for elapsed in range(100*MS, duration_ns, 100*MS):
            self.refresh(start+elapsed)
            self.s.tick(self.now)
            assert self.s.status_label == "Stopped"
        self.refresh(start+duration_ns)
        return self.s.button_b(False, "operator", self.s.session_epoch, self.now)


def test_startup_requires_explicit_identity_calibration_release_and_acquisition():
    rig = Rig()
    assert rig.s.status_label == "Ready"
    assert all(c.latest is None and not c.grabbed for c in rig.s.channels.values())
    assert not rig.s.submit_intent(rig.intent(), rig.now)
    rig.acquire()
    assert rig.s.submit_intent(rig.intent(), rig.now)
    assert rig.s.channels["left"].mode == MotionMode.HOLDING  # Admission is not plant execution.


def test_unauthorized_preview_second_owner_and_unsupported_channel_cannot_change_authority():
    rig = Rig()
    before = rig.s.stamp("left")
    assert not rig.s.connect("attacker", "session-2", rig.now, authenticated=True)
    assert not rig.s.stop("bad", "attacker", "session-1", rig.now)
    assert not rig.s.grip("neck", True, "operator", "session-1", rig.now)
    assert rig.s.stamp("left") == before
    other = Supervisor(robot_id="sim", config_hash="c", model_hash="m", source_clock_epoch="xr",
                       plant_clock_epoch="plant", resolve_capture=lambda _: None)
    assert not other.connect("preview", "s", rig.now, authenticated=True, preview=True)
    assert not other.connect("operator", "s", rig.now)


@pytest.mark.parametrize("fault", ("robot", "participant", "model", "frame", "profile"))
def test_production_domain_boundary_rejects_wrong_identity_or_unregistered_presented_frame(fault):
    rig = Rig()
    rig.acquire()
    intent = rig.intent()
    if fault == "robot":
        intent = replace(intent, robot_id="another-robot")
    elif fault == "participant":
        intent = replace(intent, participant_id="preview")
    elif fault == "model":
        intent = replace(intent, stamp=replace(intent.stamp, model_hash="other-model"))
    elif fault == "frame":
        intent = replace(intent, presented_frame=replace(rig.frame, reference=replace(rig.ref, frame_id=999)))
    else:
        intent = replace(intent, presented_frame=replace(rig.frame, reference=replace(rig.ref, profile_hash="wrong-profile")))
    assert not rig.s.submit_intent(intent, rig.now)
    assert rig.s.channels["left"].latest is None


@pytest.mark.parametrize("age_ms,accepted", ((199, True), (200, False), (201, False)))
def test_input_original_age_boundary(age_ms, accepted):
    rig = Rig()
    rig.acquire()
    source = rig.time(rig.now-age_ms*MS, epoch="xr")
    assert rig.s.submit_intent(rig.intent(source=source), rig.now) is accepted


@pytest.mark.parametrize("age_ms,accepted", ((249, True), (250, True), (251, False)))
def test_feedback_original_age_inclusive_boundary(age_ms, accepted):
    rig = Rig()
    old = rig.now
    rig.now += age_ms*MS
    obs = Observation("left", 99, (rig.time(old+1),)*3, (0, 0), (0, 0), (0, 0))
    # +1ns ensures original sample advances while retaining integer-ms edge.
    actual_now = old+1+age_ms*MS
    assert rig.s.observe(obs, actual_now) is accepted


@pytest.mark.parametrize("age_ms,accepted", ((499, True), (500, False), (501, False)))
def test_presented_capture_age_boundary(age_ms, accepted):
    rig = Rig()
    rig.acquire()
    old_frame = rig.frame
    rig.refresh(rig.now+age_ms*MS, frame=False)
    assert rig.s.submit_intent(rig.intent(frame=old_frame), rig.now) is accepted


def test_uncertainty_and_clock_proof_expiry_are_conservative():
    rig = Rig()
    rig.acquire()
    uncertain = SourceTime("xr", rig.now-200*MS, rig.now-190*MS, rig.now+MS, original_ns=123)
    assert not rig.s.submit_intent(rig.intent(source=uncertain), rig.now)
    assert not rig.s.submit_intent(rig.intent(source=SourceTime("xr", rig.now, rig.now+1, rig.now+MS)), rig.now)
    assert not rig.s.submit_intent(rig.intent(source=SourceTime("old-xr", rig.now, rig.now, rig.now+MS)), rig.now)
    assert not rig.s.submit_intent(rig.intent(source=SourceTime("xr", rig.now-1, rig.now-1, rig.now-1)), rig.now)


def test_latest_slot_rejects_replay_and_keeps_genuinely_fresh_unchanged_goal():
    rig = Rig()
    rig.acquire()
    first = rig.intent()
    assert rig.s.submit_intent(first, rig.now)
    rig.refresh()
    assert not rig.s.submit_intent(replace(first, sequence=1), rig.now)
    fresh = rig.intent(sequence=2)
    assert fresh.goal == first.goal
    assert rig.s.submit_intent(fresh, rig.now)
    assert rig.s.channels["left"].latest is fresh
    assert not rig.s.submit_intent(first, rig.now)
    assert not rig.s.submit_intent(replace(fresh, sequence=1), rig.now)


def test_clock_interval_tightening_cannot_be_confused_with_source_regression():
    rig = Rig()
    rig.acquire()
    a = rig.intent(source=SourceTime("xr", rig.now-10*MS, rig.now, rig.now+10*MS, original_ns=10))
    assert rig.s.submit_intent(a, rig.now)
    b = rig.intent(sequence=1, source=SourceTime("xr", rig.now-9*MS, rig.now-1, rig.now+10*MS, original_ns=11))
    assert rig.s.submit_intent(b, rig.now)


def test_opposite_arm_traffic_does_not_renew_left_source_and_fresh_intact_grab_can_resume():
    rig = Rig()
    rig.active("left")
    rig.active("right")
    start = rig.now
    for seq in range(1, 5):
        rig.refresh(start+seq*50*MS)
        assert rig.s.submit_intent(rig.intent("right", seq), rig.now)
        rig.s.tick(rig.now)
    left, right = rig.s.channels["left"], rig.s.channels["right"]
    assert left.mode == MotionMode.BRAKING and left.reason == "source_expired"
    assert left.grabbed  # Intact gap, unlike tracking/session invalidation.
    assert right.mode == MotionMode.ACTIVE
    assert rig.s.submit_intent(rig.intent("left", 1), rig.now)
    assert rig.s.commit(rig.candidate("left"), rig.now, measured_acceleration=(0, 0), path_and_brake_validated=True)


def test_video_freeze_cannot_be_hidden_by_new_decoded_frames_or_fresh_inputs():
    rig = Rig()
    rig.active()
    presented = rig.frame
    start = rig.now
    for seq in range(1, 5):
        rig.refresh(start+seq*100*MS)  # New registry frames exist and are presented globally.
        assert rig.s.submit_intent(rig.intent(sequence=seq, frame=presented), rig.now)
        rig.s.tick(rig.now)
    rig.refresh(start+500*MS)
    rig.s.tick(rig.now)  # Latest input age100ms, feedback fresh, referenced old frame500ms.
    assert rig.s.channels["left"].reason == "video_stale"
    assert rig.s.events[-1].source_age_upper_ns == 100*MS


def test_feedback_freeze_while_commands_and_pixels_advance_holds_only_dependency():
    rig = Rig()
    rig.active()
    start = rig.now
    for seq in range(1, 3):
        rig.refresh(start+seq*100*MS, channels=("right",))
        assert rig.s.submit_intent(rig.intent(sequence=seq), rig.now)
    rig.refresh(start+251*MS, channels=("right",))
    rig.s.tick(rig.now)
    assert rig.s.channels["left"].reason == "feedback_stale"


@pytest.mark.parametrize("fault", ("cached", "changed_without_time", "field_skew", "future", "wrong_epoch"))
def test_feedback_coherence_faults_invalidate_grab(fault):
    rig = Rig()
    rig.active()
    previous = rig.s.channels["left"].observation
    now = rig.now+10*MS
    times = (rig.time(now),)*3
    position = previous.position
    if fault == "cached":
        times = previous.field_times
    if fault == "changed_without_time":
        times, position = previous.field_times, (1, 2)
    if fault == "field_skew":
        times = (rig.time(now), rig.time(now-3*MS), rig.time(now))
    if fault == "future":
        times = (rig.time(now+1),)*3
    if fault == "wrong_epoch":
        times = (rig.time(now, epoch="old-plant"),)*3
    obs = Observation("left", previous.sequence+1, times, position, (0, 0), (0, 0))
    assert not rig.s.observe(obs, now)
    assert not rig.s.channels["left"].grabbed
    assert rig.s.channels["left"].mode == MotionMode.BRAKING


def test_selected_candidate_cannot_cross_stop_barrier_but_new_acquisition_works():
    """F03/E05 equivalent ordering using a genuinely selected worker result."""
    rig = Rig()
    rig.active()
    candidate = rig.candidate()
    selected, release = threading.Event(), threading.Event()
    outcomes = []

    def worker():
        selected.set()
        assert release.wait(2)
        outcomes.append(rig.s.commit(candidate, rig.now, measured_acceleration=(0, 0), path_and_brake_validated=True))

    thread = threading.Thread(target=worker)
    thread.start()
    assert selected.wait(2)
    assert rig.s.stop("stop-action", "operator", rig.s.session_epoch, rig.now)
    generation = rig.s.stop_generation
    assert rig.s.stop("stop-action", "operator", rig.s.session_epoch, rig.now)
    assert rig.s.stop_generation == generation
    release.set()
    thread.join(2)
    assert not thread.is_alive()
    assert outcomes == [False]


@pytest.mark.parametrize("field,value", (("config_hash", "other"), ("model_hash", "other"),
                                        ("scene_revision", 1), ("calibration_revision", 100),
                                        ("stop_generation", 100), ("grab_generation", 100),
                                        ("session_epoch", "retired")))
def test_candidate_identity_fences_every_relevant_revision(field, value):
    rig = Rig()
    rig.active()
    candidate = rig.candidate(stamp=replace(rig.s.stamp("left"), **{field: value}))
    assert not rig.s.commit(candidate, rig.now, measured_acceleration=(0, 0), path_and_brake_validated=True)


def test_candidate_checks_momentum_acceleration_coupled_proof_and_deadline():
    rig = Rig()
    rig.active()
    candidate = rig.candidate()
    assert not rig.s.commit(candidate, rig.now, measured_acceleration=(0, .04), path_and_brake_validated=True)
    assert not rig.s.commit(replace(candidate, origin_velocity=(.03, 0)), rig.now, measured_acceleration=(0, 0), path_and_brake_validated=True)
    assert not rig.s.commit(replace(candidate, coupled_revision=candidate.coupled_revision-1), rig.now,
                            measured_acceleration=(0, 0), path_and_brake_validated=True)
    assert not rig.s.commit(replace(candidate, source_deadline_ns=candidate.source_deadline_ns+1), rig.now,
                            measured_acceleration=(0, 0), path_and_brake_validated=True)
    assert not rig.s.commit(replace(candidate, planning_deadline_ns=rig.now), rig.now,
                            measured_acceleration=(0, 0), path_and_brake_validated=True)
    assert not rig.s.commit(candidate, rig.now, measured_acceleration=(0, 0))
    rig.refresh(position=.005, velocity=.01)
    assert rig.s.commit(candidate, rig.now, measured_acceleration=(0, .02), path_and_brake_validated=True)


def test_release_invalidates_pursuit_and_tracking_recovery_requires_real_release():
    rig = Rig()
    rig.active()
    old = rig.s.channels["left"].latest
    assert rig.s.grip("left", False, "operator", rig.s.session_epoch, rig.now)
    assert rig.s.channels["left"].latest is None
    assert not rig.s.submit_intent(old, rig.now)
    rig.refresh()
    rig.rest()
    rig.acquire()
    rig.s.set_tracking("left", False, rig.now)
    rig.s.set_tracking("left", True, rig.now)
    assert rig.s.channels["left"].release_required
    rig.s.grip("left", True, "operator", rig.s.session_epoch, rig.now)
    assert rig.s.begin_grab("left", "still-held", "operator", rig.s.stamp("left"), POSE,
                            rig.seq["left"], rig.now, geometry_qualified=True) is None
    rig.s.grip("left", False, "operator", rig.s.session_epoch, rig.now)
    assert rig.acquire(action_id="deliberate-new-grab")


def test_reconnect_held_grip_retired_callback_and_old_work_cannot_resume():
    rig = Rig()
    old = rig.active()
    rig.s.disconnect("session-1", rig.now)
    assert rig.s.status_label == "Disconnected"
    assert rig.s.connect("operator", "session-2", rig.now, authenticated=True)
    assert not rig.s.disconnect("session-1", rig.now)  # F02 retired-room callback.
    assert rig.s.connected
    assert rig.s.channels["left"].release_required
    for name in rig.s.channels:
        rig.s.set_tracking(name, True, rig.now)
    assert not rig.s.calibrate("operator", "session-2", rig.now)  # Grip still held.
    rig.s.grip("left", False, "operator", "session-2", rig.now)
    rig.refresh()
    rig.rest()
    assert rig.s.calibrate("operator", "session-2", rig.now)
    rig.acquire(action_id="new-session-grab")
    assert not rig.s.commit(old, rig.now, measured_acceleration=(0, 0), path_and_brake_validated=True)
    rig.s.disconnect("session-2", rig.now)
    assert not rig.s.connect("operator", "session-1", rig.now, authenticated=True)


def test_pending_acquire_edge_survives_repeated_held_samples_until_ack():
    rig = Rig()
    rig.s.grip("left", True, "operator", "session-1", rig.now)
    expected = rig.s.stamp("left")
    for _ in range(5):
        rig.s.grip("left", True, "operator", "session-1", rig.now)
    ack = rig.s.begin_grab("left", "delayed-begin", "operator", expected, POSE, rig.seq["left"], rig.now, geometry_qualified=True)
    assert ack is not None
    assert rig.s.begin_grab("left", "delayed-begin", "operator", expected, POSE, rig.seq["left"], rig.now, geometry_qualified=True) == ack


def test_gain_and_recenter_change_only_while_both_grips_released():
    rig = Rig()
    before = rig.s.calibration_revision
    rig.acquire()
    assert not rig.s.configure_mapping(3., "operator", "session-1", rig.now)
    assert not rig.s.calibrate("operator", "session-1", rig.now)
    assert rig.s.translation_gain == 2. and rig.s.calibration_revision == before
    rig.s.grip("left", False, "operator", "session-1", rig.now)
    assert rig.s.configure_mapping(3., "operator", "session-1", rig.now)
    assert rig.s.translation_gain == 3. and rig.s.calibration_revision == before+1
    assert rig.s.calibrate("operator", "session-1", rig.now)


def test_missing_fresh_tracking_never_becomes_ready_by_default():
    rig = Rig()
    rig.s.disconnect("session-1", rig.now)
    assert rig.s.connect("operator", "session-2", rig.now, authenticated=True)
    rig.refresh()
    rig.rest()
    assert not rig.s.calibrate("operator", "session-2", rig.now)
    assert all(not c.tracked for c in rig.s.channels.values())


@pytest.mark.parametrize("args", (("", 1, "p"), ("e", True, "p"), ("e", -1, "p"), ("e", 1, "")))
def test_frame_reference_requires_exact_typed_identity(args):
    with pytest.raises(ValueError):
        FrameReference(*args)


@pytest.mark.parametrize("duration_ms,requests_reset", ((1999, False), (2000, True), (2001, True)))
def test_fresh_stopped_b_gesture_boundary_and_ack(duration_ms, requests_reset):
    rig = Rig()
    rig.active()
    rig.stop_and_rest()
    request = rig.reset_gesture(duration_ms*MS)
    assert (request is not None) is requests_reset
    assert rig.s.stop_latched
    if request:
        assert rig.s.status_label == "Resuming"
        assert rig.s.acknowledge_reset(request, rig.now)
        assert rig.s.status_label == "Ready"
        assert all(c.latest is None and not c.grabbed for c in rig.s.channels.values())
        assert not rig.s.acknowledge_reset(request, rig.now)
    else:
        assert rig.s.status_label == "Stopped"


def test_original_stop_press_held_two_seconds_never_resets():
    rig = Rig()
    rig.s.button_b(True, "operator", "session-1", rig.now)
    start = rig.now
    for elapsed in range(100*MS, 2_100*MS, 100*MS):
        rig.refresh(start+elapsed)
        rig.rest()
        assert rig.s.button_b(True, "operator", "session-1", rig.now) is None
    assert rig.s.button_b(False, "operator", "session-1", rig.now) is None
    assert rig.s.stop_latched


@pytest.mark.parametrize("interruption", ("focus", "health", "tracking", "clock", "stick", "grip", "new_stop"))
def test_transient_gesture_interruption_cannot_be_erased_by_recovery(interruption):
    rig = Rig()
    rig.stop_and_rest()
    start = rig.now
    rig.s.button_b(True, "operator", "session-1", rig.now)
    rig.refresh(start+100*MS)
    if interruption in ("focus", "health", "clock", "stick"):
        attribute = {"focus": "focused", "health": "healthy", "clock": "clock_valid", "stick": "sticks_neutral"}[interruption]
        rig.s.set_health(rig.now, **{attribute: False})
        rig.s.set_health(rig.now, **{attribute: True})
    elif interruption == "tracking":
        rig.s.set_tracking("left", False, rig.now)
        rig.s.set_tracking("left", True, rig.now)
        rig.refresh()
        rig.rest()
    elif interruption == "grip":
        rig.s.grip("left", True, "operator", "session-1", rig.now)
        rig.s.grip("left", False, "operator", "session-1", rig.now)
    else:
        rig.s.stop("new-stop", "operator", "session-1", rig.now)
        rig.refresh()
        rig.rest()
    for elapsed in range(200*MS, 2_100*MS, 100*MS):
        rig.refresh(start+elapsed)
        rig.s.tick(rig.now)
    assert rig.s.button_b(False, "operator", "session-1", rig.now) is None
    assert rig.s.stop_latched


def test_health_gap_without_ticks_cannot_be_hidden_by_late_fresh_observations():
    rig = Rig()
    rig.stop_and_rest()
    rig.s.button_b(True, "operator", "session-1", rig.now)
    rig.refresh(rig.now+2_001*MS)
    assert rig.s.button_b(False, "operator", "session-1", rig.now) is None
    assert rig.s.stop_latched


def test_stop_dominates_delayed_reset_ack_and_false_rest_claim():
    rig = Rig()
    rig.stop_and_rest()
    request = rig.reset_gesture()
    assert request
    rig.s.stop("stop-after-reset-request", "operator", "session-1", rig.now)
    assert not rig.s.acknowledge_reset(request, rig.now)
    rig.refresh(velocity=.02)
    assert not rig.s.mark_rest("left", rig.seq["left"], rig.now, braking_reference_complete=True)
    assert rig.s.status_label == "Stopping"


def test_bounded_sessions_events_and_truthful_idle_status():
    rig = Rig(event_capacity=3, session_capacity=1)
    assert len(rig.s.events) == 3 and rig.s.events_dropped > 0
    rig.s.tick(rig.now+251*MS)
    assert rig.s.status_label == "Holding"
    assert rig.s.blockers["left"] == "feedback_stale"
    rig.s.disconnect("session-1", rig.now+251*MS)
    assert not rig.s.connect("operator", "session-2", rig.now+251*MS, authenticated=True)
    assert len(rig.s._used_sessions) == 1


def run_complete_trace():
    """Reusable exact M1 trace; caller may persist it in an immutable trial."""
    rig = Rig()
    rig.active("left")
    rig.active("right")
    rig.refresh(velocity=.01)
    rig.s.grip("left", False, "operator", "session-1", rig.now)
    rig.refresh()
    rig.rest()
    rig.s.grip("right", False, "operator", "session-1", rig.now)
    rig.refresh()
    rig.rest()
    rig.acquire("left", "regrab")
    assert rig.s.submit_intent(rig.intent("left", sequence=0), rig.now)
    assert rig.s.commit(rig.candidate("left"), rig.now, measured_acceleration=(0, 0), path_and_brake_validated=True)
    rig.stop_and_rest()
    request = rig.reset_gesture()
    assert request and rig.s.acknowledge_reset(request, rig.now)
    assert rig.s.status_label == "Ready"
    return [asdict(event) for event in rig.s.events]


def test_complete_deterministic_start_acquire_release_regrab_stop_reset_trace(tmp_path):
    trace = run_complete_trace()
    assert trace == run_complete_trace()
    kinds = [event["kind"] for event in trace]
    assert kinds.count("begin_grab") == 3
    assert kinds.count("commit") == 3
    assert kinds[-1] == "reset_ack"
    path = tmp_path / "m1-complete-trace.json"
    path.write_text(json.dumps(trace, indent=2)+"\n")
    assert json.loads(path.read_text()) == trace


def test_numerical_rest_retraction_cancels_pending_reset_acknowledgment():
    r = Rig()
    r.stop_and_rest()
    r.reset_gesture()
    request = r.s.pending_reset
    assert request is not None
    assert r.s.invalidate_stationary("left", r.seq["left"], r.now, reason="measured_acceleration_not_stationary")
    assert r.s.pending_reset is None
    assert not r.s.channels["left"].stationary
    assert not r.s.acknowledge_reset(request, r.now)
