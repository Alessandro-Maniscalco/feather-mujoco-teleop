"""Deterministic retirement boundaries over the actual native intent endpoint."""
import base64
from dataclasses import replace
import json
from pathlib import Path
from queue import Empty, Queue
import threading

import pytest
from operator_gateway import OperatorGateway
from teleop_v2.audited_latest import AuditedLatestSlot
from teleop_v2.loopback import IntentSender
from teleop_v2.operator_link import OperatorEndpoint
from teleop_v2.transport import decode_intent, encode_intent

ROOT=Path(__file__).resolve().parents[1]


def originals():
    rows=json.loads((ROOT/'operator/camera/test/control-wire-fixtures.json').read_text())
    wire=decode_intent(base64.b64decode(next(r['bytes_b64'] for r in rows if r['name']=='intent')))
    return tuple(encode_intent(replace(wire,channel='left',sequence=n,
        source_time_ns=wire.source_time_ns+n)) for n in (1,2))


class TakenQueue(Queue):
    """Pause after dequeue, before the writer regains control; no sleep race."""
    def __init__(self):
        super().__init__(maxsize=16)
        self.taken=threading.Event()
        self.resume=threading.Event()

    def get(self,*args,**kwargs):
        result=super().get(*args,**kwargs)
        self.taken.set()
        if not self.resume.wait(2):raise RuntimeError('controlled dequeue was not released')
        return result


@pytest.mark.parametrize('count',[1,2])
def test_retirement_fences_dequeued_originals_before_native_publication(count):
    left=AuditedLatestSlot('send_left','pose-wire')
    right=AuditedLatestSlot('send_right','pose-wire')
    native_stop=threading.Event()
    writer_stop=threading.Event()
    endpoint=OperatorEndpoint(Queue(),Queue(),Queue(),lambda raw:True,
        IntentSender(left,right,native_stop,threading.Event()),Queue())
    gateway=OperatorGateway(dict(bootstrap={'clock_epoch':'browser-clock'},endpoint=endpoint))
    incoming=TakenQueue()
    gateway.outgoing=incoming
    results=[];done=threading.Event()
    packets=originals()[:count]
    incoming.put_nowait((tuple(('intent',raw)for raw in packets),results,done))
    writer=threading.Thread(target=gateway._publish,args=(writer_stop,False))
    writer.start()
    try:
        assert incoming.taken.wait(2)
        gateway.retire()
        assert not native_stop.is_set()  # Retirement precedes native-route teardown.
        incoming.resume.set()
        assert done.wait(2)
        assert results==[False]*count
        with pytest.raises(Empty):left.get_nowait()
        assert gateway.counts['intents']==0
    finally:
        incoming.resume.set();writer_stop.set()
        writer.join(2);assert not writer.is_alive()
        left.close();right.close()


def gateway_with(intent_sender=lambda raw:True,action_sender=lambda raw:True):
    return OperatorGateway(dict(bootstrap={'clock_epoch':'browser-clock'},
        endpoint=OperatorEndpoint(Queue(),Queue(),Queue(),action_sender,intent_sender,Queue())))


def enqueue(gateway,raws,priority=False,kind='intent'):
    result=[];done=threading.Event()
    (gateway.priority if priority else gateway.outgoing).put_nowait(
        (tuple((kind,raw)for raw in raws),result,done))
    return result,done


@pytest.mark.parametrize('priority',[False,True])
def test_queued_retirement_returns_explicit_false_receipts_without_calls(priority):
    calls=[]
    gateway=gateway_with(lambda raw:calls.append(raw),lambda raw:calls.append(raw))
    pending=[enqueue(gateway,originals(),priority)for _ in range(8 if priority else 16)]
    assert gateway.retire() is True
    assert calls==[]
    for result,done in pending:assert done.is_set()and result==[False,False]
    assert gateway.counts['retired_offer_losses']==2*len(pending)
    assert gateway.retire() is True  # Idempotent; no invented extra losses.


def test_blocked_ordinary_call_does_not_block_stop_or_retirement_and_later_packet_is_rejected():
    from teleop_v2.loopback import ActionSender
    from teleop_v2.actions import decode_action
    entered=threading.Event();release=threading.Event();stop=threading.Event()
    ordinary_native=Queue();priority_native=Queue()
    native_stop=threading.Event();actual_action=ActionSender(
        ordinary_native,priority_native,native_stop,threading.Event())
    calls=[]
    def blocked(raw):
        entered.set()
        assert release.wait(3),'test endpoint was not released'
        calls.append(raw)
        return True
    gateway=gateway_with(blocked,actual_action)
    ordinary_result,ordinary_done=enqueue(gateway,originals())
    ordinary=threading.Thread(target=gateway._publish,args=(stop,False))
    priority=threading.Thread(target=gateway._publish,args=(stop,True))
    rows=json.loads((ROOT/'operator/camera/test/control-wire-fixtures.json').read_text())
    stop_raw=base64.b64decode(next(r['bytes_b64']for r in rows if r['name']=='stop'))
    ordinary.start();priority.start()
    try:
        assert entered.wait(2)
        priority_result,priority_done=enqueue(gateway,[stop_raw],True,'action')
        assert priority_done.wait(2)and priority_result==[True]
        assert priority_native.get_nowait()==stop_raw
        assert decode_action(stop_raw).action_type=='stop'
        assert gateway.retire() is False
        assert not ordinary_done.is_set()and not release.is_set()
        release.set()
        assert ordinary_done.wait(2)
        assert ordinary_result==[True,False]and calls==[originals()[0]]
        assert gateway.retire() is True
    finally:
        release.set();stop.set()
        for thread in (ordinary,priority):
            thread.join(2);assert not thread.is_alive()


@pytest.mark.parametrize('priority',[False,True])
def test_reentrant_retirement_does_not_wait_or_cancel_an_entered_call(priority):
    results=[]
    def endpoint(raw):
        results.append(gateway.retire())
        return True
    gateway=gateway_with(endpoint,endpoint)
    receipts,done=enqueue(gateway,originals(),priority)
    stop=threading.Event()
    thread=threading.Thread(target=gateway._publish,args=(stop,priority))
    thread.start()
    try:
        assert done.wait(2)
        thread.join(2);assert not thread.is_alive()
        assert results==[False]and receipts==[True,False]
        assert gateway.retire() is True
    finally:stop.set();thread.join(2)


def test_blocked_endpoint_cannot_report_clean_writer_teardown():
    entered=threading.Event();release=threading.Event();stop=threading.Event()
    def blocked(raw):
        entered.set()
        assert release.wait(4),'test endpoint was not released'
        return True
    gateway=gateway_with(blocked)
    result,done=enqueue(gateway,[originals()[0]])
    reader=threading.Thread(target=gateway.run,args=(stop,))
    reader.start()
    try:
        assert entered.wait(2)
        assert gateway.retire() is False
        reader.join(2)
        assert not reader.is_alive()and not done.is_set()
        assert gateway.failure=='native_input_writers_not_quiescent'
        assert any(t.is_alive()for t in gateway.senders)
        release.set();assert done.wait(2)and result==[True]
        for thread in gateway.senders:
            thread.join(2);assert not thread.is_alive()
        assert gateway.retire() is True
        assert gateway.failure=='native_input_writers_not_quiescent'
    finally:
        release.set();stop.set();reader.join(2)
        for thread in gateway.senders:thread.join(2)


def test_stop_while_dequeued_also_fences_the_native_offer():
    calls=[];gateway=gateway_with(lambda raw:calls.append(raw)or True)
    incoming=TakenQueue();gateway.outgoing=incoming
    results,done=enqueue(gateway,originals())
    stop=threading.Event();writer=threading.Thread(target=gateway._publish,args=(stop,False))
    writer.start()
    try:
        assert incoming.taken.wait(2)
        stop.set();incoming.resume.set()
        assert done.wait(2)and results==[False,False]and calls==[]
        writer.join(2);assert not writer.is_alive()
    finally:incoming.resume.set();stop.set();writer.join(2)


def test_unexpected_native_endpoint_failure_is_visible_and_retires_other_queued_offers():
    def failed(raw):raise OSError('controlled closed backing slot')
    gateway=gateway_with(failed)
    _,done=enqueue(gateway,[originals()[0]])
    waiting,waiting_done=enqueue(gateway,[originals()[1]])
    stop=threading.Event();escaped=[]
    def writer():
        try:gateway._publish(stop,False)
        except BaseException as error:escaped.append(error)
    thread=threading.Thread(target=writer);thread.start()
    try:
        assert done.wait(2)
        thread.join(2);assert not thread.is_alive()
        assert gateway.failure=='OSError:controlled closed backing slot'
        assert stop.is_set()and gateway.retired.is_set()
        assert waiting_done.is_set()and waiting==[False]
        assert escaped==[]
    finally:stop.set();gateway.retire();thread.join(2)
