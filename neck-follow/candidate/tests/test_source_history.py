"""Actual candidate history boundary; fake clocks do not certify native timing."""
from dataclasses import replace
import pickle

import numpy as np
import pinocchio as pin
import pytest

from teleop_v2.domain import FrameReference, GenerationStamp, Intent, PresentedFrame, SourceTime
from teleop_v2.mapping import Pose, matrix_quaternion
from teleop_v2.source_history import SourceHistory, estimate_rate, expiry
from teleop_v2.workers import _snapshot


def sample(sequence, t, *, width=0, position=None, rotation=None):
    return Intent("left", "operator", GenerationStamp("session", 1, 1, "config", "model", 1, 1), sequence,
        SourceTime("clock", t-width, t+width, t+1_000_000_000, t),
        Pose((0., 0., .004*t/1e9) if position is None else position,
             (0., 0., 0., 1.) if rotation is None else matrix_quaternion(rotation)),
        PresentedFrame(FrameReference("camera", sequence, "profile"), t+width, t+1_000_000_000), "robot")


def test_actual_history_bounded_original_clocks_si_units_and_owned_snapshot():
    history = SourceHistory()
    for sequence in range(1, 101):
        intent = sample(sequence, round(sequence*1e9/60), width=500_000)
        now = intent.source.latest_ns
        history.observe(intent, now)
        snapshot = pickle.loads(_snapshot(history.snapshot()))
        rate = estimate_rate(snapshot, intent, now)
        assert rate.admitted and rate.samples <= 8
        assert snapshot[-1][0] == intent and snapshot[-1][1] == now
        assert rate.expiry_ns == intent.source.earliest_ns + 200_000_000
        assert intent.source.latest_ns - snapshot[0][0].source.earliest_ns <= 100_000_000
        if sequence > 1:
            np.testing.assert_allclose(rate.linear, (0, 0, .004), atol=1e-14, rtol=0)
    history.reset()
    assert snapshot and not history.snapshot()


@pytest.mark.parametrize("field,value", [("channel", "right"), ("participant_id", "other"), ("robot_id", "other")])
def test_identity_change_never_shares_derivative(field, value):
    history = SourceHistory()
    history.observe(sample(1, 20_000_000), 20_000_000)
    intent = replace(sample(2, 40_000_000), **{field:value})
    assert history.observe(intent, 40_000_000) == "identity_reset"
    rate = estimate_rate(history.snapshot(), intent, 40_000_000)
    assert rate.admitted and rate.samples == 1 and rate.linear == (0, 0, 0)


@pytest.mark.parametrize("field,value", [("session_epoch", "new"), ("grab_generation", 2), ("stop_generation", 2),
    ("config_hash", "new"), ("model_hash", "new"), ("scene_revision", 2), ("calibration_revision", 2)])
def test_every_generation_and_clock_epoch_resets(field, value):
    history = SourceHistory()
    history.observe(sample(1, 20_000_000), 20_000_000)
    intent = sample(2, 40_000_000)
    intent = replace(intent, stamp=replace(intent.stamp, **{field:value}))
    assert history.observe(intent, 40_000_000) == "identity_reset"
    intent = replace(sample(3, 60_000_000), source=replace(sample(3, 60_000_000).source, clock_epoch="other"))
    assert history.observe(intent, 60_000_000) == "identity_reset"
    assert estimate_rate(history.snapshot(), intent, 60_000_000).linear == (0, 0, 0)


@pytest.mark.parametrize("kind", ["sequence", "original", "overlap", "width", "expired", "future", "proof", "receipt"])
def test_invalid_admission_clears_history(kind):
    history = SourceHistory()
    history.observe(sample(10, 100_000_000, width=1_000_000), 101_000_000)
    intent, now = sample(11, 120_000_000, width=1_000_000), 121_000_000
    if kind == "sequence": intent = replace(intent, sequence=9)
    elif kind == "original": intent = replace(intent, source=replace(intent.source, original_ns=99_000_000))
    elif kind == "overlap": intent = sample(11, 102_000_000, width=1_000_000)
    elif kind == "width": intent = sample(11, 120_000_000, width=1_000_001); now = 122_000_000
    elif kind == "expired": now = 319_000_000
    elif kind == "future": now = 120_000_000
    elif kind == "proof": intent = replace(intent, source=replace(intent.source, proof_expires_ns=120_000_000))
    elif kind == "receipt": now = 99_000_000
    history.observe(intent, now)
    assert not history.snapshot()
    assert estimate_rate(history.snapshot(), intent, now).linear == (0, 0, 0)


def test_duplicate_never_renews_capture_or_admission_and_mutation_clears():
    history = SourceHistory()
    intent = sample(1, 20_000_000)
    history.observe(intent, 20_000_000)
    assert history.observe(intent, 219_999_999) == "duplicate"
    assert history.snapshot() == ((intent, 20_000_000),)
    assert estimate_rate(history.snapshot(), intent, 219_999_999).expiry_ns == 220_000_000
    changed = replace(intent, goal=Pose((0, 0, 1), intent.goal.orientation))
    assert history.observe(changed, 219_999_999) == "duplicate_mutation"
    assert not history.snapshot()


@pytest.mark.parametrize("mutation", ["list", "too_many", "bad_entry", "future_receipt", "duplicate", "reordered", "cross_identity", "wrong_newest", "lost_reset"])
def test_worker_revalidation_rejects_malformed_or_cross_reset_snapshot(mutation):
    first, newest = sample(1, 20_000_000), sample(2, 40_000_000)
    snapshot = ((first, 20_000_000), (newest, 40_000_000))
    if mutation == "list": snapshot = list(snapshot)
    elif mutation == "too_many": snapshot *= 5
    elif mutation == "bad_entry": snapshot = (first,)
    elif mutation == "future_receipt": snapshot = ((first, 50_000_000), (newest, 40_000_000))
    elif mutation == "duplicate": snapshot = (snapshot[0], snapshot[0], snapshot[1])
    elif mutation == "reordered": snapshot = tuple(reversed(snapshot))
    elif mutation == "cross_identity": snapshot = ((replace(first, robot_id="other"), 20_000_000), snapshot[1])
    elif mutation == "wrong_newest": newest = sample(3, 40_000_000)
    elif mutation == "lost_reset": snapshot = ((first, 20_000_000), (sample(3, 90_000_000), 90_000_000)); newest = snapshot[-1][0]
    rate = estimate_rate(snapshot, newest, newest.source.latest_ns)
    assert not rate.admitted and rate.linear == rate.angular == (0, 0, 0)
    assert rate.expiry_ns == expiry(newest)


@pytest.mark.parametrize("axis", range(3))
@pytest.mark.parametrize("sign", [-1, 1])
def test_worker_spatial_angular_frame_and_large_origin(axis, sign):
    history = SourceHistory()
    origin = 4_000_000_000_000_000_000
    base = pin.exp3(np.array([.3, -.2, .1]))
    omega = np.eye(3)[axis] * sign * .02
    for sequence in range(1, 20):
        t = round(sequence*1e9/60)
        intent = sample(sequence, origin+t, width=500_000, position=(0, 0, .004*t/1e9), rotation=pin.exp3(omega*t/1e9)@base)
        now = origin+t+500_000
        history.observe(intent, now)
        rate = estimate_rate(history.snapshot(), intent, now)
        if sequence > 1:
            np.testing.assert_allclose(rate.angular, omega, atol=1e-12, rtol=0)
            np.testing.assert_allclose(rate.linear, (0, 0, .004), atol=1e-14, rtol=0)


def test_saturated_rate_and_fresh_stationary_goal_are_bounded():
    history = SourceHistory()
    history.observe(sample(1, 20_000_000), 20_000_000)
    newest = sample(2, 40_000_000, position=(1, 2, 3), rotation=pin.exp3(np.array([.5, .1, .2])))
    history.observe(newest, 40_000_000)
    rate = estimate_rate(history.snapshot(), newest, 40_000_000)
    assert rate.saturated and np.linalg.norm(rate.linear) <= .020+1e-15 and np.linalg.norm(rate.angular) <= .1+1e-15
    for sequence in range(3, 20):
        newest = replace(sample(sequence, sequence*20_000_000), goal=newest.goal)
        history.observe(newest, sequence*20_000_000)
    rate = estimate_rate(history.snapshot(), newest, newest.source.latest_ns)
    assert rate.linear == (0, 0, 0)
    np.testing.assert_allclose(rate.angular, (0, 0, 0), atol=1e-15, rtol=0)
