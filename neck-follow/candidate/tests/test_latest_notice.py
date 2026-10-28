"""Real bounded shared slots at native notice and source endpoint boundaries."""
from dataclasses import replace
from queue import Empty

import pytest

from teleop_v2.domain import FrameReference
from teleop_v2.loopback import IntentSender, LATEST_NOTICE_CAPACITY, offer_latest_notice
from teleop_v2.shared_slot import LatestSharedSlot, SharedFlag
from teleop_v2.transport import ParsedIntent, encode_intent, intent_from_owned_event
from test_transport import message


def notice(side, sequence):
    if side=="decoded":
        return {"kind":"decoded","reference":FrameReference("capture",sequence,"geometry"),
            "capture_ns":sequence*10_000_000,"decode_ns":sequence*10_000_000+1,"width":320,"height":240}
    raw=encode_intent(replace(message(),channel=side,sequence=sequence,source_time_ns=sequence*10_000_000))
    return {"kind":"intent","participant_id":"operator","data":raw,"parsed_intent":ParsedIntent(raw),
        "received_ns":sequence*10_000_000+1}


@pytest.mark.parametrize("side",["left","right","decoded"])
@pytest.mark.parametrize("consume_first",[False,True])
def test_single_write_handles_unconsumed_or_already_consumed_predecessor(side,consume_first):
    slot=LatestSharedSlot(LATEST_NOTICE_CAPACITY);prefix="decoded_handoff" if side=="decoded" else "intent_handoff"
    counts={prefix+"_dropped":0,prefix+"_replaced":0}
    try:
        old,new=notice(side,31),notice(side,32)
        assert offer_latest_notice(slot,old,counts,prefix)
        if consume_first:assert slot.get_nowait()==old
        original_get=slot.get_nowait
        def producer_read_forbidden():raise AssertionError("producer must not consume")
        slot.get_nowait=producer_read_forbidden
        assert offer_latest_notice(slot,new,counts,prefix)
        slot.get_nowait=original_get
        received=slot.get_nowait();assert received==new
        if side!="decoded":
            wire=intent_from_owned_event(received)
            assert wire.source_time_ns==320_000_000 and wire.sequence==32
        else:assert received['capture_ns']==320_000_000
        assert counts=={prefix+"_dropped":0,prefix+"_replaced":int(not consume_first)}
        assert slot.qsize()==0
        with pytest.raises(Empty):slot.get_nowait()
    finally:slot.close()


def test_oversize_refusal_retains_original_notice_and_counts_true_drop():
    slot=LatestSharedSlot(LATEST_NOTICE_CAPACITY);counts={"intent_handoff_dropped":0,"intent_handoff_replaced":0}
    try:
        original=notice("left",31)
        assert offer_latest_notice(slot,original,counts,"intent_handoff")
        assert not offer_latest_notice(slot,b'x'*(LATEST_NOTICE_CAPACITY+1),counts,"intent_handoff")
        assert slot.get_nowait()==original
        assert counts=={"intent_handoff_dropped":1,"intent_handoff_replaced":0}
    finally:slot.close()


@pytest.mark.parametrize("side",["left","right"])
def test_real_source_endpoint_preserves_latest_wire_and_other_arm(side):
    left,right=LatestSharedSlot(LATEST_NOTICE_CAPACITY),LatestSharedSlot(LATEST_NOTICE_CAPACITY)
    stop,ready=SharedFlag(),SharedFlag();ready.set()
    sender=IntentSender(left,right,stop,ready)
    try:
        slots={"left":left,"right":right};other="right" if side=="left" else "left"
        untouched=notice(other,30)["data"];assert sender(untouched)
        first=notice(side,31)["data"];last=notice(side,32)["data"]
        assert sender(first) and sender(last)
        assert slots[side].get_nowait()==last and slots[other].get_nowait()==untouched
        stop.set()
        with pytest.raises(RuntimeError):sender(last)
    finally:left.close();right.close()
