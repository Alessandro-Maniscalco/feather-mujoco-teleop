"""Owned strict-parse handoff must cache syntax only, never authority."""
from dataclasses import FrozenInstanceError, replace
import pickle

import pytest

from teleop_v2.actions import ParsedAction, encode_action, parse_action
from teleop_v2.domain import MS
from teleop_v2.transport import ClockProof
from test_actions import ActionRig
from test_domain import Rig


def test_strict_receipt_preserves_original_bytes_and_is_immutable_across_local_ipc():
    r = ActionRig()
    raw = encode_action(r.action("stop"))
    parsed = parse_action(raw)
    copied = pickle.loads(pickle.dumps(parsed, protocol=5))
    assert copied == parsed and copied.raw == raw
    assert copied.action.source_time_ns == r.now
    with pytest.raises(FrozenInstanceError):
        copied.action.sequence = 900
    with pytest.raises(FrozenInstanceError):
        copied.raw = b"{}"
    with pytest.raises(ValueError):
        ParsedAction(b"{}")


def test_raw_and_preparsed_boundaries_have_identical_complete_grab_stop_reset_trace():
    def run(preparsed):
        r = ActionRig()
        if preparsed:
            r.dispatcher.dispatch = lambda raw, now, **kwargs: r.dispatcher.dispatch_parsed(parse_action(raw), now, **kwargs)
        acknowledgments = [r.send(r.wire_grab())]
        r.refresh()
        acknowledgments.append(r.state("release", False, "left"))
        r.stop_ready()
        acknowledgments.append(r.hold()[0])
        return acknowledgments, r.s.events, r.s.stop_latched, r.s.calibration_revision
    raw = run(False)
    assert raw == run(True)
    assert raw[0][0].accepted and raw[0][-1].reason == "reset_acknowledged"


@pytest.mark.parametrize("change,reason", (("time", "action_expired"), ("clock", "clock_epoch"),
    ("config", "action_generation"), ("participant", None), ("session", None)))
def test_preparse_never_caches_permission(change, reason):
    r = ActionRig()
    r.refresh()
    edge = r.states[("neutral", "global")]
    parsed = parse_action(encode_action(r.action("neutral", pressed=True, edge_generation=edge[1], edge_source_ns=edge[2])))
    participant = "operator"
    if change == "time": r.refresh(r.now+200*MS)
    elif change == "clock": r.s.revise(r.now, source_clock_epoch="new-clock")
    elif change == "config": r.s.revise(r.now, config_hash="new-config")
    elif change == "participant": participant = "intruder"
    elif change == "session":
        assert r.s.disconnect(r.s.session_epoch,r.now)
        assert r.s.connect("operator", "new-session", r.now, authenticated=True)
    ack = r.dispatcher.dispatch_parsed(parsed,r.now,authenticated_participant=participant,proof=r.proof)
    if reason is None: assert ack is None
    else: assert not ack.accepted and ack.reason == reason


def test_dispatch_parsed_rejects_unparsed_bytes_and_mutable_dictionaries():
    r=ActionRig()
    for value in (b"{}", {}, r.action("stop")):
        assert r.dispatcher.dispatch_parsed(value,r.now,authenticated_participant="operator",proof=r.proof) is None
    assert not r.s.stop_latched


@pytest.mark.parametrize("restart_sequence", (False,True))
def test_new_clock_epoch_resets_source_ordering_and_ack_namespace(restart_sequence):
    r=ActionRig()
    r.refresh()
    r.s.revise(r.now,source_clock_epoch="xr-restarted")
    action=r.action("neutral",pressed=True,edge_generation=0,edge_source_ns=1)
    action=replace(action,clock_epoch="xr-restarted",source_time_ns=1,
                   sequence=1 if restart_sequence else action.sequence)
    proof=ClockProof("xr-restarted",r.now-1,r.now-1,r.now,r.now+10_000*MS,0)
    ack=r.send(action,proof=proof)
    assert ack.accepted and r.s.sticks_neutral
    assert set(r.dispatcher._leases)=={"neutral:global"}
    old=replace(action,clock_epoch="xr")
    assert r.send(old).reason=="clock_epoch"


def test_new_clock_stop_sequence_cannot_collide_with_prior_domain_action_cache():
    r=ActionRig()
    first=r.action("stop")
    assert r.send(first).accepted
    r.refresh();r.rest();r.heartbeat_inputs()
    assert r.state("b",False).accepted
    assert r.hold()[0].reason=="reset_acknowledged"
    assert not r.s.stop_latched
    generation=r.s.stop_generation
    r.s.revise(r.now,source_clock_epoch="xr-restarted")
    action=replace(r.action("stop"),sequence=first.sequence,clock_epoch="xr-restarted",source_time_ns=1)
    proof=ClockProof("xr-restarted",r.now-1,r.now-1,r.now,r.now+10_000*MS,0)
    assert r.send(action,proof=proof).accepted
    assert r.s.stop_latched and r.s.stop_generation==generation+1


def test_clock_epoch_a_b_a_is_rejected_before_any_other_revision_mutation():
    r=ActionRig()
    old=r.action("stop")
    r.s.revise(r.now,source_clock_epoch="clock-b")
    with pytest.raises(ValueError,match="reused"):
        r.s.revise(r.now,source_clock_epoch="xr",config_hash="must-not-change")
    assert r.s.source_clock_epoch=="clock-b" and r.s.config_hash=="config"
    assert r.send(old).reason=="clock_epoch"
    assert not r.s.stop_latched


def test_clock_history_exhaustion_retires_authority_without_eviction():
    r=Rig(source_clock_capacity=2)
    r.s.revise(r.now,source_clock_epoch="clock-b")
    with pytest.raises(ValueError,match="fresh session"):
        r.s.revise(r.now,source_clock_epoch="clock-c")
    assert not r.s.connected and r.s.source_clock_epoch=="clock-b"
    assert r.s._used_source_clocks=={"xr","clock-b"}
    assert not r.s.connect("operator","session-1",r.now,authenticated=True)
    assert r.s.connect("operator","session-2",r.now,authenticated=True)
    assert r.s._used_source_clocks=={"clock-b"}
    with pytest.raises(ValueError,match="reused"):
        r.s.revise(r.now,source_clock_epoch="clock-b")
    r.s.revise(r.now,source_clock_epoch="xr")
    assert r.s.source_clock_epoch=="xr"  # Old-session packets are still fenced.


@pytest.mark.parametrize("capacity",(0,True,1025))
def test_clock_history_capacity_is_explicitly_bounded(capacity):
    with pytest.raises(ValueError):Rig(source_clock_capacity=capacity)
