"""Delivered ACK completion must not roll back current client authority."""
from dataclasses import replace
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from teleop_v2.actions import decode_action,encode_action,encode_ack
from teleop_v2.domain import MS
from test_scripted_actions import ClientRig


def reordered_b():
    r=ClientRig();r.prepare()
    old=next(decode_action(raw) for raw in r.step(deliver=False) if decode_action(raw).action_type=="b")
    r.client.set_state("b","global",True,source_ns=r.rig.now+1)
    new=next(decode_action(raw) for raw in r.step(deliver=False) if decode_action(raw).action_type=="b")
    dispatch=lambda action:r.dispatcher.dispatch(encode_action(action),
        r.rig.now,authenticated_participant="operator",proof=r.proof)
    new_ack=dispatch(new);old_ack=dispatch(old)
    assert new_ack.accepted and not old_ack.accepted and old_ack.reason=="action_reordered"
    r.client._receive("simulator",encode_ack(new_ack),r.rig.now)
    return r,old,new,old_ack


def state(client):
    return (client._stamp,client._grabs,dict(client._ack_sequences),dict(client._state_acks),
            dict(client._acquisitions),client._presentation_receipt,client._last_reset_serial)


def test_priority_stop_rejection_closes_older_request_without_state_regression():
    r,old,new,ack=reordered_b();before=state(r.client)
    r.client._receive("simulator",encode_ack(ack),r.rig.now)
    assert old.action_id not in r.client._pending
    row=next(row for row in r.client._history if row.get('kind')=='ack' and row['action_id']==old.action_id)
    assert not row['accepted'] and not row['state_applied'] and row['reason']=='action_reordered'
    assert state(r.client)==before and r.rig.s.stop_latched
    assert r.client._ack_sequences[('b','global')]==new.sequence
    # The exact completed request cannot later be counted as an expired one.
    r.client._pending.clear();expired=r.client._expired
    r.client.sample(old.source_time_ns+200*MS)
    assert r.client._expired==expired


@pytest.mark.parametrize('change',['sender','identity','sequence','session','future','expired','inconsistent_grab'])
def test_invalid_receipt_cannot_use_completion_path(change):
    r,old,_,ack=reordered_b();sender='simulator';now=r.rig.now
    if change=='sender':sender='operator'
    elif change=='identity':ack=replace(ack,action_id='unknown')
    elif change=='sequence':ack=replace(ack,sequence=ack.sequence+10)
    elif change=='session':ack=replace(ack,stamp=replace(ack.stamp,session_epoch='retired'))
    elif change=='future':ack=replace(ack,ack_time_ns=now+1)
    elif change=='expired':now=old.source_time_ns+200*MS
    raw=encode_ack(ack)
    if change=='inconsistent_grab':
        payload=json.loads(raw);payload['grab_generation']=1
        raw=json.dumps(payload).encode()
    before=state(r.client)
    r.client._receive(sender,raw,now)
    assert old.action_id in r.client._pending and state(r.client)==before
    assert not any(row.get('kind')=='ack' and row['action_id']==old.action_id for row in r.client._history)


def test_received_positive_grant_after_release_is_complete_but_cannot_reacquire():
    r=ClientRig();r.prepare();identity=r.grab(ack=False)
    ack=next(a for a in r.receipts if a.action_id==identity);assert ack.accepted
    r.client.set_state('grip','left',False,source_ns=r.rig.now)
    r.step(deliver=False)
    before=state(r.client)
    r.client._receive('simulator',encode_ack(ack),r.rig.now)
    assert identity not in r.client._pending and state(r.client)==before
    assert not r.client._acquisitions
    row=next(row for row in r.client._history if row.get('kind')=='ack' and row['action_id']==identity)
    assert row['accepted'] and not row['state_applied']
    count=len(r.client._history)
    r.client._receive('simulator',encode_ack(ack),r.rig.now)
    assert len(r.client._history)==count and not r.client._acquisitions
