"""Original identity/order and child-death retention at actual latest slots."""
from dataclasses import replace
import multiprocessing as mp
import os
from queue import Empty
import signal
import time

import pytest

from teleop_v2.audited_latest import AuditedLatestSlot,notice_identity
from teleop_v2.domain import FrameReference
from teleop_v2.shared_slot import SharedFlag
from teleop_v2.transport import ParsedIntent,encode_intent
from test_transport import message


def pose(sequence=31,source=None,side='left',event=False,**changes):
    wire=replace(message(),channel=side,sequence=sequence,source_time_ns=sequence*10_000_000 if source is None else source,**changes)
    raw=encode_intent(wire)
    return {'kind':'intent','participant_id':'operator','data':raw,'parsed_intent':ParsedIntent(raw),'received_ns':wire.source_time_ns+1} if event else raw


def decoded(frame=1,capture=100,epoch='capture',decode=None):
    return {'kind':'decoded','reference':FrameReference(epoch,frame,'geometry'),
        'capture_ns':capture,'decode_ns':capture+1 if decode is None else decode,'width':320,'height':240}


@pytest.mark.parametrize('event',[False,True])
@pytest.mark.parametrize('side',['left','right'])
def test_original_pose_identity_is_bound_across_unread_replacement(event,side):
    slot=AuditedLatestSlot(('received_' if event else 'send_')+side,'pose-event' if event else 'pose-wire')
    try:
        first,last=pose(side=side,event=event),pose(32,side=side,event=event)
        slot.put_nowait(first);slot.put_nowait(last)
        assert slot.get_nowait()==last
        with pytest.raises(Empty):slot.get_nowait()
        receipt=slot.evidence();offers=[r for r in receipt['producer']['rows'] if r[0]=='offer']
        publications=[r for r in receipt['producer']['rows'] if r[0]=='publish']
        assert [r[4:6] for r in offers]==[[31,310_000_000],[32,320_000_000]]
        assert [r[2] for r in publications]==[1,2] and [r[5] for r in publications]==[0,1]
        assert receipt['slot_version']==receipt['reader_ack_version']==4
        assert receipt['raw_overwrites']==1 and receipt['pending'] is None
        assert [r[0] for r in receipt['consumer']['rows']]==['copy','ack']
        assert notice_identity(slot.kind,last)[1:3]==(32,320_000_000)
    finally:slot.close()


def test_duplicate_older_and_conflicting_pose_never_replace_newest():
    slot=AuditedLatestSlot('send_left','pose-wire')
    try:
        original=pose();slot.put_nowait(original);slot.put_nowait(original)
        slot.put_nowait(pose(30));slot.put_nowait(pose(position=(.7,.2,.3)))
        assert slot.get_nowait()==original
        rows=slot.evidence()['producer']['rows']
        assert [r[7] for r in rows if r[0]=='offer']==['published','duplicate','out_of_order','identity_conflict']
        assert slot.overwrites==0
    finally:slot.close()


def test_decoded_duplicate_keeps_original_time_and_epoch_return_is_retired():
    slot=AuditedLatestSlot('decoded','decoded')
    try:
        original=decoded();slot.put_nowait(original);slot.put_nowait(decoded(decode=500))
        assert slot.get_nowait()==original
        current=decoded(capture=600,epoch='new');slot.put_nowait(current)
        slot.put_nowait(decoded(frame=2,capture=700))
        assert slot.get_nowait()==current
        dispositions=[r[7] for r in slot.evidence()['producer']['rows'] if r[0]=='offer']
        assert dispositions==['published','duplicate','published','retired_stream']
    finally:slot.close()


def publish_then_wait(slot,ready):
    slot.put_nowait(pose());slot.put_nowait(pose(32));ready.set()
    while True:time.sleep(.01)


def test_creator_retains_both_original_publications_when_child_is_killed():
    slot=AuditedLatestSlot('send_left','pose-wire');ready=SharedFlag()
    child=mp.get_context('spawn').Process(target=publish_then_wait,args=(slot,ready));child.start()
    try:
        assert ready.wait(3);child.kill();child.join(2);assert child.exitcode==-signal.SIGKILL
        evidence=slot.evidence()
        assert len([r for r in evidence['producer']['rows'] if r[0]=='publish'])==2
        assert evidence['pending']['identity'][1:3]==(32,320_000_000)
        assert slot.get_nowait()==pose(32)
        assert [r[0] for r in slot.evidence()['consumer']['rows']]==['copy','ack']
    finally:
        if child.is_alive():child.kill();child.join(2)
        slot.close()


def test_wrong_endpoint_or_changed_original_receipt_is_refused():
    slot=AuditedLatestSlot('received_left','pose-event')
    try:
        with pytest.raises(ValueError,match='endpoint_channel'):slot.put_nowait(pose(side='right',event=True))
        event=pose(event=True);event['data']=pose(32)
        with pytest.raises(ValueError,match='parse receipt'):slot.put_nowait(event)
        assert slot.evidence()['slot_version']==0
    finally:slot.close()


def test_full_evidence_budget_stays_visible_without_blocking_latest_value():
    slot=AuditedLatestSlot('send_left','pose-wire',journal_capacity=1)
    try:
        slot.put_nowait(pose(31));slot.put_nowait(pose(32))
        assert slot.get_nowait()==pose(32)
        assert slot.evidence()['producer']['dropped']>0
    finally:slot.close()


def test_maximum_valid_wire_fits_both_original_record_and_value_slot():
    wire=message()
    for field in ('robot_id','participant_id','session_epoch','config_hash','model_hash','clock_epoch'):
        for length in range(len(getattr(wire,field))+1,129):
            candidate=replace(wire,**{field:'x'*length})
            try:encode_intent(candidate)
            except ValueError:break
            wire=candidate
    raw=encode_intent(wire);assert len(raw)==1200
    slot=AuditedLatestSlot('send_left','pose-wire')
    try:
        slot.put_nowait(raw);assert slot.get_nowait()==raw
        assert slot.evidence()['producer']['dropped']==0
    finally:slot.close()
