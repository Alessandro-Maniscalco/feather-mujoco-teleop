"""R19: late authenticated Stop removes permission without extending leases."""
from dataclasses import replace
from queue import Empty
from types import SimpleNamespace
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from teleop_v2.actions import encode_action
from teleop_v2.domain import MS
from test_actions import ActionRig
from test_owned_control import setup, close
from test_candidate_runtime import rig, START
import browser_actions


def request(r, kind):
    if kind == 'stop':
        return r.action('stop')
    return r.action('b', pressed=True, edge_generation=1, edge_source_ns=r.now)


@pytest.mark.parametrize('kind', ['stop', 'b'])
@pytest.mark.parametrize('mode', ['missing', 'expired'])
def test_unqualified_permission_removal_preserves_dispatcher_state(kind, mode):
    r = ActionRig()
    a = request(r, kind)
    if mode == 'expired':
        r.refresh(r.now + 200 * MS)
    before = (dict(r.dispatcher._cursors), dict(r.dispatcher._leases))
    ack = r.send(a, proof=None if mode == 'missing' else r.proof)
    assert ack.accepted and ack.reason == 'stopped' and r.s.stop_latched
    assert before == (r.dispatcher._cursors, r.dispatcher._leases)
    assert r.s._gesture_start is None and r.s.pending_reset is None


def test_priority_native_ingress_keeps_proofless_original_for_owner():
    r, ingress, channels, counts, errors, trace = setup()
    try:
        a = request(r, 'b')
        raw = encode_action(a)
        assert ingress.local_operator(raw, 'teleop.stop.v1')
        event = channels['received_stop'].get_nowait()
        assert event['data'] == raw and event['participant_id'] == 'operator'
        ack = r.dispatcher.dispatch_parsed(event['parsed_action'], r.now,
            authenticated_participant=event['participant_id'], proof=None,
            owned_received_ns=event['received_ns'])
        assert ack.accepted and r.s.stop_latched and r.s._gesture_start is None
    finally:
        close(channels)


def test_browser_owner_pump_proofless_stop():
    runtime, _ = rig()
    acks = []
    from teleop_v2.actions import WireAction, parse_action
    stamp = replace(runtime.supervisor.stamp('left'), grab_generation=0)
    action = WireAction('stop', 'stop-original', 'sim', 'operator', 'global', stamp, 1, START, 'local-monotonic')
    raw = encode_action(action)
    class Transport:
        def take_browser_clock_receipt(self): raise Empty
        def offer_dispatch_ack(self, ack): acks.append(ack); return True
    events = [dict(kind='action', parsed_action=parse_action(raw), participant_id='operator', data=raw, received_ns=START-1)]
    route = SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='profile')), transport=Transport(),
                            sync_revision=lambda: None, take_control_events=lambda: events)
    owner = browser_actions.BrowserActions(runtime, route)
    from unittest.mock import patch
    with patch.object(browser_actions.time, 'monotonic_ns', return_value=START):
        owner.pump([])
    assert runtime.supervisor.stop_latched and acks[0].accepted
    assert owner.rows[0]['raw_hex'] == raw.hex() and owner.rows[0]['clock_qualified'] is False


@pytest.mark.parametrize('field,value', [
    ('config_hash', 'other-config'), ('model_hash', 'other-model'),
    ('scene_revision', 123), ('stop_generation', 123),
])
@pytest.mark.parametrize('kind', ['stop', 'b'])
def test_unqualified_stop_rejects_wrong_current_generation_and_identity(kind, field, value):
    r = ActionRig(); a = request(r, kind)
    a = replace(a, stamp=replace(a.stamp, **{field: value}))
    before = (dict(r.dispatcher._cursors), dict(r.dispatcher._leases))
    ack = r.send(a, proof=None)
    assert ack is not None and not ack.accepted and ack.reason == 'action_generation'
    assert not r.s.stop_latched and before == (r.dispatcher._cursors, r.dispatcher._leases)


@pytest.mark.parametrize('change', ['robot', 'participant', 'session', 'clock', 'disconnected'])
def test_unqualified_stop_rejects_wrong_connection_identity(change):
    r = ActionRig(); a = request(r, 'stop'); principal = 'operator'
    if change == 'robot': a = replace(a, robot_id='wrong')
    if change == 'participant': principal = 'other'
    if change == 'session': a = replace(a, stamp=replace(a.stamp, session_epoch='retired'))
    if change == 'clock': a = replace(a, clock_epoch='retired')
    if change == 'disconnected': assert r.s.disconnect(r.s.session_epoch, r.now)
    ack = r.send(a, authenticated_participant=principal, proof=None)
    assert ack is None or (not ack.accepted and ack.reason == 'clock_epoch')
    assert not r.s.stop_latched


@pytest.mark.parametrize('kind', ['stop', 'b'])
@pytest.mark.parametrize('proofless', [False, True])
def test_old_stop_generation_after_real_reset_cannot_relatch(kind, proofless):
    r = ActionRig(); old = request(r, kind)
    r.stop_ready(); assert r.hold()[0].reason == 'reset_acknowledged'
    assert not r.s.stop_latched
    generation = r.s.stop_generation
    ack = r.send(old, proof=None if proofless else r.proof)
    assert not ack.accepted and ack.reason == 'action_generation'
    assert not r.s.stop_latched and r.s.stop_generation == generation


def test_late_b_while_latched_cannot_start_reset_or_renew_any_lease():
    r = ActionRig(); r.stop_ready()
    a = request(r, 'b'); before = (dict(r.dispatcher._cursors), dict(r.dispatcher._leases))
    ack = r.send(a, proof=None)
    assert not ack.accepted and r.s.stop_latched
    assert r.s._gesture_start is None and r.s.pending_reset is None
    assert before == (r.dispatcher._cursors, r.dispatcher._leases)


def test_expired_ordinary_input_stays_rejected_without_lease_or_cursor_renewal():
    r = ActionRig(); a = r.action('focus', pressed=True, edge_generation=0, edge_source_ns=r.now)
    r.refresh(r.now + 200 * MS)
    before = (dict(r.dispatcher._cursors), dict(r.dispatcher._leases))
    ack = r.send(a)
    assert not ack.accepted and ack.reason == 'action_expired'
    assert before == (r.dispatcher._cursors, r.dispatcher._leases)


@pytest.mark.parametrize('kind', ['stop', 'b'])
def test_unusable_expired_proof_still_latches_current_stop(kind):
    r = ActionRig(); a = request(r, kind)
    expired = replace(r.proof, expires_ns=r.now)
    r.refresh(r.now + MS)
    ack = r.send(a, proof=expired)
    assert ack.accepted and r.s.stop_latched and r.s._gesture_start is None


def test_future_timestamp_with_usable_proof_is_not_treated_as_expired():
    r = ActionRig(); a = replace(request(r, 'stop'), source_time_ns=r.now + MS)
    ack = r.send(a)
    assert not ack.accepted and ack.reason == 'clock_proof' and not r.s.stop_latched


def test_nonpriority_b_held_sample_is_not_a_new_unqualified_press():
    r = ActionRig(); a = request(r, 'b')
    a = replace(a, source_time_ns=a.source_time_ns + 1)
    ack = r.send(a, proof=None)
    assert not ack.accepted and not r.s.stop_latched


def test_selected_ingress_rejects_wrong_clock_before_dispatch():
    r, ingress, channels, counts, errors, trace = setup()
    try:
        raw = encode_action(replace(request(r, 'stop'), clock_epoch='retired'))
        assert not ingress.local_operator(raw, 'teleop.stop.v1')
        assert channels['received_stop'].empty() and errors == ['invalid_action']
    finally:
        close(channels)


def test_unqualified_stop_sequence_reuse_after_reset_still_latches_current_generation():
    r = ActionRig(); first = request(r, 'stop')
    assert r.send(first).accepted
    r.refresh(); r.rest(); r.heartbeat_inputs(); assert r.state('b', False).accepted
    assert r.hold()[0].reason == 'reset_acknowledged' and not r.s.stop_latched
    current = replace(request(r, 'stop'), sequence=first.sequence)
    ack = r.send(current, proof=None)
    assert ack.accepted and r.s.stop_latched


def test_wrong_generation_b_press_cancels_active_reset_gesture():
    r = ActionRig(); r.stop_ready(); r.refresh()
    assert r.state('b', True).accepted and r.s._gesture_start is not None
    r.refresh()
    a = request(r, 'b')
    a = replace(a, edge_generation=r.states[('b', 'global')][1]+1,
                stamp=replace(a.stamp, stop_generation=a.stamp.stop_generation - 1))
    ack = r.send(a)
    assert not ack.accepted and r.s.stop_latched and r.s._gesture_start is None
    assert r.s.pending_reset is None


def test_selected_native_ingress_to_browser_owner_proofless_stop():
    from teleop_v2.actions import WireAction
    from teleop_v2.owned_control import ControlBinding, NativeControlIngress, POLICY
    from unittest.mock import patch
    runtime, _ = rig(); _, _, channels, counts, errors, trace = setup()
    binding = ControlBinding.from_runtime(runtime)
    ingress = NativeControlIngress(channels, counts, errors.append, trace,
        SimpleNamespace(browser_epoch=binding.clock_epoch), policy=POLICY,
        binding=binding, clock=lambda: START-1)
    stamp = replace(runtime.supervisor.stamp('left'), grab_generation=0)
    action = WireAction('stop', 'native-original', 'sim', 'operator', 'global', stamp, 1, START, binding.clock_epoch)
    raw = encode_action(action); acks = []
    class Transport:
        def take_browser_clock_receipt(self): raise Empty
        def offer_dispatch_ack(self, ack): acks.append(ack); return True
    try:
        assert ingress.local_operator(raw, 'teleop.stop.v1')
        event = channels['received_stop'].get_nowait()
        route = SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='profile')),
            transport=Transport(), sync_revision=lambda: None, take_control_events=lambda: [event])
        owner = browser_actions.BrowserActions(runtime, route)
        with patch.object(browser_actions.time, 'monotonic_ns', return_value=START): owner.pump([])
        assert runtime.supervisor.stop_latched and len(acks) == 1 and acks[0].accepted
        row = owner.rows[0]
        assert row['raw_hex'] == raw.hex() and row['native_received_ns'] == START-1
        assert row['control_provenance']['policy'] == POLICY and row['clock_qualified'] is False
    finally:
        close(channels)


@pytest.mark.parametrize('kind', ['stop', 'b'])
@pytest.mark.parametrize('mode', ['missing', 'expired'])
def test_exact_unqualified_stop_retry_returns_original_receipt_without_relatching(kind, mode):
    r = ActionRig(); a = request(r, kind)
    if mode == 'expired': r.refresh(r.now + 200 * MS)
    proof = None if mode == 'missing' else r.proof
    first = r.send(a, proof=proof)
    assert first.accepted and first.reason == 'stopped' and r.s.stop_latched
    generation = r.s.stop_generation
    before = (dict(r.dispatcher._cursors), dict(r.dispatcher._leases), len(r.s.events))
    r.refresh(r.now + MS)
    # Refreshing observations adds unrelated events: measure only retry effects.
    before = (dict(r.dispatcher._cursors), dict(r.dispatcher._leases), len(r.s.events))
    retry = r.send(a, proof=proof)
    assert retry == first and retry.ack_time_ns == first.ack_time_ns
    assert r.s.stop_latched and r.s.stop_generation == generation
    assert before == (r.dispatcher._cursors, r.dispatcher._leases, len(r.s.events))
    assert r.s._gesture_start is None and r.s.pending_reset is None


@pytest.mark.parametrize('kind', ['stop', 'b'])
def test_proof_qualified_exact_retry_is_original_ack(kind):
    r = ActionRig(); a = request(r, kind)
    first = r.send(a, proof=None); generation = r.s.stop_generation
    r.refresh(r.now + MS)
    retry = r.send(a, proof=r.proof)
    assert retry == first and r.s.stop_latched and r.s.stop_generation == generation
    assert r.s._gesture_start is None and r.s.pending_reset is None


@pytest.mark.parametrize('kind', ['stop', 'b'])
@pytest.mark.parametrize('change', ['config', 'model', 'scene', 'grabs', 'payload', 'clock', 'participant'])
def test_unqualified_retry_never_replays_receipt_after_binding_changes(kind, change):
    r = ActionRig(); a = request(r, kind)
    first = r.send(a, proof=None)
    assert first.accepted and r.s.stop_latched
    principal = 'operator'
    if change == 'config': r.s.revise(r.now, config_hash='new-config')
    if change == 'model': r.s.revise(r.now, model_hash='new-model')
    if change == 'scene': r.s.revise(r.now, scene_revision=r.s.scene_revision+1)
    if change == 'grabs': r.s._brake('left', 'test_generation_fence', r.now, invalidate=True)
    if change == 'payload': a = replace(a, action_id='different-payload')
    if change == 'clock': a = replace(a, clock_epoch='old-clock')
    if change == 'participant': principal = 'intruder'
    retry = r.send(a, proof=None, authenticated_participant=principal)
    assert retry is None or not retry.accepted
    assert retry != first and r.s.stop_latched
    assert r.s._gesture_start is None and r.s.pending_reset is None


@pytest.mark.parametrize('kind', ['stop', 'b'])
@pytest.mark.parametrize('mode', ['missing', 'expired'])
def test_exact_unqualified_retry_after_actual_reset_does_not_replay(kind, mode):
    r = ActionRig(); a = request(r, kind)
    first = r.send(a, proof=None); assert first.accepted
    r.refresh(); r.rest(); r.heartbeat_inputs(); assert r.state('b', False).accepted
    assert r.hold()[0].reason == 'reset_acknowledged' and not r.s.stop_latched
    generation = r.s.stop_generation
    retry = r.send(a, proof=None if mode == 'missing' else r.proof)
    assert not retry.accepted and retry != first
    assert not r.s.stop_latched and r.s.stop_generation == generation


def test_b_release_supersedes_old_unqualified_b_ack():
    r = ActionRig(); a = request(r, 'b')
    first = r.send(a, proof=None); assert first.accepted
    r.refresh(); assert r.state('b', False).accepted
    retry = r.send(a, proof=None)
    assert not retry.accepted and retry != first and r.s.stop_latched
    assert r.s._gesture_start is None and r.s.pending_reset is None
