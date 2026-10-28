"""Clock-unqualified requests have explicit negative receipts, never authority."""
from dataclasses import replace
from pathlib import Path
from queue import Empty
from types import SimpleNamespace
import sys
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from teleop_v2.actions import encode_action,parse_action,decode_ack,encode_ack,WireAction
from test_actions import ActionRig
from test_candidate_runtime import rig,START
import browser_actions

@pytest.mark.parametrize('kind',['stop','calibrate','begin_grab'])
def test_owned_current_action_without_clock_has_explicit_negative_ack_and_no_permission(kind):
    r=ActionRig();action=r.wire_grab()if kind=='begin_grab'else r.action(kind)
    stamp=r.s.stamp('left');before=(r.s.stop_latched,r.s.calibrated,r.s.channels['left'].grabbed,r.s.channels['left'].latest)
    ack=r.send(action,proof=None)
    assert ack is not None and not ack.accepted and ack.reason=='clock_proof'
    assert ack.action_id==action.action_id and ack.sequence==action.sequence and ack.anchor is None
    assert decode_ack(encode_ack(ack))==ack
    assert r.s.stamp('left')==stamp and before==(r.s.stop_latched,r.s.calibrated,r.s.channels['left'].grabbed,r.s.channels['left'].latest)
    assert not r.calls

@pytest.mark.parametrize('elapsed,accepted',[(199_999_999,True),(200_000_000,False)])
def test_negative_clock_receipt_does_not_poison_or_extend_original_stop_retry(elapsed,accepted):
    r=ActionRig();original=r.action('stop');raw=encode_action(original)
    assert not r.send(original,proof=None).accepted
    r.refresh(r.now+elapsed);ack=r.dispatcher.dispatch(raw,r.now,authenticated_participant='operator',proof=r.proof)
    assert ack.accepted is accepted and r.s.stop_latched is accepted
    if not accepted:assert ack.reason=='action_expired'

def test_clock_negative_receipt_cannot_reflect_another_participant_or_retired_session():
    r=ActionRig();action=r.action('stop')
    assert r.send(action,authenticated_participant='other',proof=None)is None
    old=replace(action,stamp=replace(action.stamp,session_epoch='retired'))
    assert r.send(old,proof=None)is None
    assert not r.s.stop_latched

def test_browser_owner_records_original_unqualified_request_and_negative_ack(monkeypatch):
    runtime,_=rig();acks=[]
    stamp=replace(runtime.supervisor.stamp('left'),grab_generation=0)
    action=WireAction('stop','original-stop','sim','operator','global',stamp,1,START,'local-monotonic')
    raw=encode_action(action)
    class Transport:
        def take_browser_clock_receipt(self):raise Empty
        def offer_dispatch_ack(self,ack):acks.append(ack);return True
    events=[dict(kind='action',parsed_action=parse_action(raw),participant_id='operator',data=raw,received_ns=START-1)]
    route=SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='profile')),transport=Transport(),
                          sync_revision=lambda:None,take_control_events=lambda:events)
    owner=browser_actions.BrowserActions(runtime,route)
    monkeypatch.setattr(browser_actions.time,'monotonic_ns',lambda:START)
    owner.pump([])
    assert owner.counts['actions']==owner.counts['acks']==owner.counts['unqualified_clock']==1
    assert not runtime.supervisor.stop_latched and not runtime.supervisor.clock_valid
    assert len(acks)==1 and not acks[0].accepted and acks[0].reason=='clock_proof'
    row=owner.rows[0];assert row['raw_hex']==raw.hex()and row['native_received_ns']==START-1
    assert row['clock_qualified']is False and row['ack_offered']is True
