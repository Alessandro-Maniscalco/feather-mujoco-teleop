"""Fresh physical release is safe evidence, never operation permission.

Reproduces R13: an ineligible released sample and restored current tracking plus
fresh press share an owned ingress batch. Virtual plant observations only.
"""
from dataclasses import replace

import pytest

from teleop_v2.domain import MS
from test_enable_actions import OperationRig
from test_owned_ingress_batch import batch
from test_y_gesture import AcquiredY, CONTEXT


@pytest.mark.parametrize("enabled", [False, True])
def test_fresh_release_when_operation_unavailable_allows_later_eligible_new_press(enabled):
    f = AcquiredY(enabled)
    assert f.sample(eligible=False) is None
    # Ineligible owner ticks do not manufacture a held button from a fresh
    # released observation. No operation is possible until a fresh press.
    f.gesture.tick(f.time + MS, context=f.context, eligible=False)
    request = f.sample(pressed=True)
    if enabled:
        assert request is None
        for _ in range(59):
            assert f.sample() is None
        assert f.sample().kind == "disable"
    else:
        assert request.kind == "enable"


@pytest.mark.parametrize("fault", ["pressed_unavailable", "release_expired", "context", "clock", "replay", "future"])
def test_released_observation_never_bypasses_press_or_original_identity_fences(fault):
    f = AcquiredY(True)
    f.sample(eligible=False)
    if fault == "pressed_unavailable":
        f.sample(pressed=True, eligible=False)
    elif fault == "release_expired":
        f.sample(advance_ms=200, pressed=True)
    elif fault == "context":
        f.context = ("replacement", *CONTEXT)
        f.sample(pressed=True)
    elif fault == "clock":
        f.gesture.tick(f.time + MS, context=("replacement-clock", *CONTEXT), eligible=True)
        f.context = ("replacement-clock", *CONTEXT)
        f.sample(pressed=True)
    elif fault == "replay":
        prior = f.gesture.last["source"]
        assert f.gesture.update(pressed=True, edge_generation=1, edge=prior,
            source=prior, now_ns=f.time, context=f.context, enabled=True,
            eligible=True) is None
        f.sample(pressed=True, eligible=False)
    else:
        # Future release is not a fresh physical observation.
        f = AcquiredY(True)
        f.sample(eligible=False, width_ns=MS)
        f.sample(pressed=True)
    for _ in range(70):
        assert f.sample() is None


def test_actual_release_then_fresh_press_in_one_recovered_ingress_batch():
    r = OperationRig()
    r.dispatcher.ingress_policy = "complete_owned_ingress_before_expiry_v1"
    r.enable()
    r.pulse(False)
    r.refresh(r.now + MS)
    # R13 prior tracking evidence reaches its original200ms upper-age bound
    # while repeated pre-release-generation TRUE packets cannot renew it.
    cursor = r.dispatcher._leases["tracking:left"]
    stale = replace(cursor.source, earliest_ns=r.now - 200 * MS,
                    latest_ns=r.now - 200 * MS, original_ns=r.now - 200 * MS)
    r.dispatcher._leases["tracking:left"] = replace(cursor, source=stale)
    with batch(r):
        release = r.state("y", False)
        assert not release.accepted and release.reason == "y_authority_unavailable"
        r.now += 1_113_194  # Exact negative-release -> fresh-press receipt delta.
        assert r.state("tracking", True, "left").accepted
        assert r.state("y", True).reason == "y_enabled"
    assert r.dispatcher.y_gesture.mode == "disable_hold"
    for _ in range(59):
        assert r.pulse(True).reason == "y_enabled"
    assert r.pulse(True).reason == "disable_requested"
    assert [q.kind for q in r.requests] == ["enable", "disable"]


def replay_original(gesture, fault=None):
    import json
    from pathlib import Path
    from teleop_v2.transport import ClockProof
    rows = json.loads((Path(__file__).parent / "fixtures/r13-original-y-proof-samples-v1.json").read_text())["rows"]
    requests = []
    pressed_count = 0
    for row in rows:
        action = row["raw"]
        values = action["payload"]
        pressed_count += values["pressed"]
        if fault == "missing_heartbeat" and 10 <= pressed_count <= 15:
            continue
        now = row["received_ns"]
        proof = ClockProof(**row["proof"])
        source = proof.map(action["source_time_ns"], now)
        edge = proof.map(values["edge_source_ns"], now)
        stamp = row["ack"]["stamp"]
        context = (stamp["session_epoch"], action["clock_epoch"], stamp["stop_generation"],
                   stamp["config_hash"], stamp["model_hash"], stamp["scene_revision"], stamp["calibration_revision"])
        eligible = row["ack"]["reason"] != "y_authority_unavailable"
        generation = values["edge_generation"]
        if fault == "eligibility_loss" and pressed_count == 20:
            eligible = False
        if fault == "authority_context" and pressed_count >= 20:
            context = (*context[:-1], context[-1] + 1)
        if fault == "edge_gap" and pressed_count == 1:
            generation += 2
        gesture.tick(now, context=context, eligible=eligible)
        request = gesture.update(pressed=values["pressed"], edge_generation=generation,
            edge=edge, source=source, now_ns=now, context=context, enabled=True,
            eligible=eligible)
        if request:
            requests.append(request)
    return requests


def test_exact_original_r13_y_sources_proofs_and_receipts_complete_once():
    from teleop_v2.y_gesture import YGesture
    requests = replay_original(YGesture())
    assert len(requests) == 1 and requests[0].kind == "disable"
    request = requests[0]
    assert request.edge_original_ns == 36_011_099_999
    assert request.source_original_ns - request.edge_original_ns >= 3_000 * MS
    assert request.recognized_ns >= 2_116_569_212_771_507 + 3_000 * MS


@pytest.mark.parametrize("fault", ["missing_heartbeat", "eligibility_loss", "authority_context", "edge_gap"])
def test_original_r13_replay_corruptions_cannot_finish_old_hold(fault):
    from teleop_v2.y_gesture import YGesture
    assert replay_original(YGesture(), fault) == []
