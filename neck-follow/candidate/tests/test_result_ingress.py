"""Metadata admission never substitutes for full numerical/authority checks."""
from dataclasses import replace
import pickle
from types import SimpleNamespace

import pytest

from teleop_v2.domain import INPUT_LIFETIME_NS, MotionMode
from teleop_v2.workers import DeferredResult, Result, _snapshot
from test_candidate_runtime import START, due, rig


def deferred(result):
    return DeferredResult.from_envelope((result.identity, result.deadline_ns,
        result.started_ns, result.finished_ns, result.error, _snapshot(result)))


def pending_result(r, *, identity="job", deadline=START):
    p = r.pending["left"]
    result = Result(identity, deadline, START-100, START-1, p.result.payload, None)
    p.result = deferred(result)
    return result


def test_fresh_deferred_result_retains_original_path_and_final_commit():
    r, intent = rig(); path = due(r, intent); expected = pending_result(r)
    r._commit_due(START)
    assert r.stats["commits"] == 1
    assert r.references["left"].path.to_dict() == path.to_dict()
    assert r.references["left"].deadline_ns == START+15_000_000
    assert r.committed_sources["left"] == intent.source
    assert r.supervisor.channels["left"].mode == MotionMode.ACTIVE
    assert expected.payload["path"].to_dict() == path.to_dict()


@pytest.mark.parametrize("fault", ("superseded", "stop", "coupled", "source_expiry"))
def test_obsolete_authority_never_materializes_numerical_graph(monkeypatch, fault):
    r, intent = rig(); due(r, intent); pending_result(r)
    now = START
    if fault == "superseded":
        r.supervisor.channels["left"].latest = replace(intent, sequence=1)
    elif fault == "stop":
        r.supervisor.stop("stop", "operator", "session", START)
    elif fault == "coupled":
        r.supervisor.coupled_revision += 1
    else:
        # Keep activation admission current while the original source expires.
        now += INPUT_LIFETIME_NS
        r.pending["left"].activation_ns = now
    def forbidden(_): raise AssertionError("obsolete payload decoded")
    monkeypatch.setattr(DeferredResult, "materialize", forbidden)
    r._commit_due(now)
    assert r.stats["commits"] == 0 and r.stats["rejected_results"] == 1
    assert r.trace.events[-1]["reason"] == "authority_commit_reject"


@pytest.mark.parametrize("fault", ("own_origin", "other_origin", "scene"))
def test_eligible_metadata_still_requires_actual_full_state_and_scene(fault):
    r, intent = rig(); due(r, intent)
    if fault == "own_origin": r.references["left"].state.velocity[0] = .01
    if fault == "other_origin":
        # Pending origin must be independent of current reference state.
        r.pending["left"].other_origin = replace(r.references["right"].state,
                                                velocity=r.references["right"].state.velocity.copy())
        r.references["right"].state.velocity[0] = .01
    if fault == "scene": r.validator.drift_valid = lambda *_: False
    pending_result(r)
    r._commit_due(START)
    assert r.stats["commits"] == 0 and r.stats["state_drift"] == 1


def test_wrong_header_cannot_change_original_deadline_or_identity():
    result = Result("a", 100, 1, 2, {"accepted":False}, None)
    value = deferred(result)
    for changed in (replace(value, identity="b"), replace(value, deadline_ns=101),
                    replace(value, started_ns=0), replace(value, finished_ns=3),
                    replace(value, error="expired_during_work")):
        with pytest.raises(ValueError, match="result_header_mismatch"):
            changed.materialize()


@pytest.mark.parametrize("change", ({"identity":[]}, {"identity":"x"*257},
    {"deadline_ns":True}, {"started_ns":-1}, {"finished_ns":2**63},
    {"started_ns":3}, {"error":[]}, {"encoded":bytearray(b"x")}, {"encoded":b""}))
def test_metadata_bounds_reject_without_unpickling(monkeypatch, change):
    fields = dict(identity="a", deadline_ns=100, started_ns=1, finished_ns=2,
                  error=None, encoded=b"not a pickle")
    fields.update(change)
    monkeypatch.setattr(pickle, "loads", lambda _: pytest.fail("decoded malformed header"))
    with pytest.raises(ValueError, match="invalid_result_envelope"):
        DeferredResult.from_envelope(tuple(fields.values()))


def test_mismatched_payload_header_fails_closed_in_runtime():
    r, intent = rig(); due(r, intent); pending_result(r)
    r.pending["left"].result = replace(r.pending["left"].result, encoded=_snapshot(Result("other",START,START-100,START-1,None,None)))
    r._commit_due(START)
    assert not r.supervisor.healthy and r.stats["commits"] == 0
    assert r.stats["rejected_results"] == 1


def test_retired_result_header_is_logged_without_payload_decode(monkeypatch):
    r, intent = rig(); due(r, intent); result = pending_result(r, identity="old")
    value = deferred(result)
    r.workers = {"left":SimpleNamespace(poll=lambda:pytest.fail("full poll"), poll_deferred=lambda:value)}
    monkeypatch.setattr(DeferredResult,"materialize",lambda _:pytest.fail("retired decode"))
    r._poll()
    assert r.trace.events[-1]["disposition"] == "retired_or_superseded"
    assert r.pending["left"].result is not value


def test_malformed_worker_envelope_latches_fault_and_still_completes_tick():
    r,_=rig()
    def broken():raise ValueError("invalid envelope")
    r.workers={"left":SimpleNamespace(poll=broken,poll_deferred=broken)}
    r.step(START+1)
    assert not r.supervisor.healthy and r.plant.revision==5
    assert r.stats["guard_faults"]==1
