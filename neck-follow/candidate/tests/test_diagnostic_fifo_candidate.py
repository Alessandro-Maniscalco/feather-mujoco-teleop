"""Qualification-only FIFO protocol and unchanged diagnostic capture contracts."""
from collections import deque
import json
import multiprocessing as mp
from multiprocessing.shared_memory import SharedMemory
import os
from pathlib import Path
from queue import Empty, Full
import signal
import sys
import time
from types import SimpleNamespace

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'qualification'))
from diagnostic_fifo import ByteFifo, FifoTraceSink, NORMAL_BYTES, CRITICAL_BYTES
from teleop_v2.diagnostics import TraceSink
from teleop_v2.evidence import canonical


def until(predicate,seconds=4):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        if predicate():return
        time.sleep(.002)
    assert predicate()


def partial_producer(queue,ready):
    def partial(offset,data):
        queue._memory.buf[offset:offset+len(data)//2]=data[:len(data)//2]
        ready.set()
        while True:time.sleep(.01)
    queue._copy_payload=partial
    queue.put_nowait(b'unpublished'*50)


@pytest.mark.parametrize('capacity',(1,2,8,512))
def test_fifo_capacity_order_wrap_and_no_hidden_overwrite(capacity):
    queue=ByteFifo(capacity,64)
    try:
        for cycle in range(3):
            payloads=[f'{cycle}:{n}'.encode() for n in range(capacity)]
            for payload in payloads:queue.put_nowait(payload)
            assert queue.qsize()==capacity
            with pytest.raises(Full):queue.put_nowait(b'overflow')
            assert [queue.get_nowait() for _ in payloads]==payloads
            with pytest.raises(Empty):queue.get_nowait()
    finally:queue.close()


def test_fifo_exact_bytes_empty_size_boundary_and_type_rejection():
    queue=ByteFifo(2,7)
    try:
        queue.put_nowait(b'');queue.put_nowait(b'1234567')
        assert queue.get_nowait()==b'' and queue.get_nowait()==b'1234567'
        with pytest.raises(Full):queue.put_nowait(b'12345678')
        with pytest.raises(TypeError):queue.put_nowait(bytearray(b'a'))
        assert queue.qsize()==0
    finally:queue.close()


def test_partial_producer_death_exposes_only_previous_complete_message():
    context=mp.get_context('spawn');queue=ByteFifo(2,1024);ready=context.Event()
    queue.put_nowait(b'committed')
    process=context.Process(target=partial_producer,args=(queue,ready));process.start()
    try:
        assert ready.wait(4)
        process.kill();process.join(1);assert not process.is_alive()
        assert queue.get_nowait()==b'committed'
        started=time.monotonic()
        for _ in range(100):
            with pytest.raises(Empty):queue.get_nowait()
        assert time.monotonic()-started<.1
        assert queue.qsize()==0
    finally:
        if process.is_alive():process.kill();process.join(1)
        name=queue._memory.name;queue.close()
        with pytest.raises(FileNotFoundError):SharedMemory(name=name)


def test_corrupt_published_length_fails_without_acknowledgement():
    queue=ByteFifo(1,8)
    try:
        queue.put_nowait(b'a')
        from diagnostic_fifo import LENGTH,HEADER_BYTES
        LENGTH.pack_into(queue._memory.buf,HEADER_BYTES,9)
        with pytest.raises(ValueError):queue.get_nowait()
        assert queue._load(64)==0
    finally:queue.close()


def test_all_original_largest_encoded_messages_fit_declared_caps():
    # Exercise original admission/encoding with maximal4300digit counters,
    # all32 full4096byte pre-events and maximal256astral-scalar fault label.
    sink=TraceSink.__new__(TraceSink)
    sink._closed=False;sink.health=SimpleNamespace(value=1);sink.pre=deque(maxlen=32)
    sink.event_serial=10**4299;sink.drops=10**4299
    sink.accepted_events=sink.accepted_faults=0
    sink.normal=ByteFifo(1,NORMAL_BYTES);sink.critical=ByteFifo(1,CRITICAL_BYTES)
    event={'text':'x'*(4096-len(canonical({'text':''})))}
    assert len(canonical(event))==4096
    try:
        for _ in range(32):assert sink.record(event);assert len(sink.normal.get_nowait())<=NORMAL_BYTES
        assert sink.fault('\U0010ffff'*256,event,epoch='\U0010ffff'*256,material_identity='\U0010ffff'*256)
        raw=sink.critical.get_nowait();assert len(raw)<=CRITICAL_BYTES
        value=json.loads(raw);assert len(value['pre'])==32 and all(row==event for row in value['pre'])
        assert value['trigger']==event and value['capture_drops']==10**4299
        # Allocation stays below6MiB even with the conservative counter bound.
        assert 128+512*((8+NORMAL_BYTES+7)//8*8)+128+8*((8+CRITICAL_BYTES+7)//8*8)<6*1024**2
    finally:sink.normal.close();sink.critical.close()


def test_nondefault_integer_bound_is_explicitly_unsupported_before_allocating(tmp_path):
    previous=sys.get_int_max_str_digits()
    try:
        sys.set_int_max_str_digits(0)
        with pytest.raises(RuntimeError,match='4300digit'):FifoTraceSink(tmp_path)
    finally:sys.set_int_max_str_digits(previous)


@pytest.mark.parametrize('factory',(TraceSink,FifoTraceSink))
def test_full_pretrigger_history_and_exact_complete_tail(factory,tmp_path):
    sink=factory(tmp_path)
    try:
        until(lambda:sink.health.value==1)
        for n in range(40):assert sink.record({'n':n,'password':'redact-me'})
        until(lambda:sink.processed_events.value==40)
        assert sink.fault('guard',{'source_ns':1,'trip_ns':200000001},epoch='epoch',material_identity='model')
        until(lambda:sink.durable_faults.value==1)
        for n in range(8):assert sink.record({'post':n})
        until(lambda:sink.processed_events.value==48)
        task=json.loads(next((tmp_path/'analysis-queue').glob('*.json')).read_text())
        capture=json.loads((tmp_path/task['evidence']).read_text());tail=json.loads((tmp_path/task['tail_evidence']).read_text())
        assert [x['n'] for x in capture['pre']]==list(range(8,40))
        assert all(x['password']=='[REDACTED]' for x in capture['pre'])
        assert tail['post']==[{'post':n} for n in range(8)]
        assert tail['complete'] and tail['missing_events']==0
        assert task['review_status']=='Needs review' and task['runtime_mutation_allowed'] is False
    finally:receipt=sink.close()
    assert receipt['capture_complete'] and receipt['accepted_events']==receipt['processed_events']==48


@pytest.mark.parametrize('factory',(TraceSink,FifoTraceSink))
def test_recurrence_and_insufficient_tail_remain_incomplete(factory,tmp_path):
    sink=factory(tmp_path)
    try:
        until(lambda:sink.health.value==1)
        assert sink.fault('repeat',{'n':1},epoch='e',material_identity='m')
        until(lambda:sink.durable_faults.value==1)
        assert sink.record({'post':1});until(lambda:sink.processed_events.value==1)
        assert sink.fault('repeat',{'n':2},epoch='e',material_identity='m')
        until(lambda:sink.durable_faults.value==2)
    finally:receipt=sink.close()
    tails=sorted((tmp_path/'incidents').glob('*-tail-*.json'))
    assert [json.loads(p.read_text())['missing_events'] for p in tails]==[7,8]
    assert not receipt['capture_complete']


def test_stopped_writer_exact512normal8critical_limits_and_forced_close(tmp_path):
    sink=FifoTraceSink(tmp_path)
    try:
        until(lambda:sink.health.value==1)
        os.kill(sink.process.pid,signal.SIGSTOP)
        until(lambda:Path(f'/proc/{sink.process.pid}/stat').read_text().split(') ')[1].startswith('T'))
        started=time.monotonic()
        for n in range(512):assert sink.record({'n':n})
        assert not sink.record({'n':512})
        for n in range(8):assert sink.fault(f'fault{n}',{'n':n},epoch='e',material_identity='m')
        assert not sink.fault('overflow',{'n':8},epoch='e',material_identity='m')
        assert time.monotonic()-started<.5
        assert sink.drops==2 and sink.accepted_events==512 and sink.accepted_faults==8
        assert [row['n'] for row in sink.pre]==list(range(481,513))
        receipt=sink.close(timeout_s=.01)
        assert receipt['forced'] and not receipt['capture_complete'] and not sink.process.is_alive()
    finally:
        if sink.process.is_alive():sink.process.kill();sink.process.join(1)
        sink.normal.close();sink.critical.close()


@pytest.mark.parametrize('factory',(TraceSink,FifoTraceSink))
def test_writer_failure_and_retention_exhaustion_are_visible(factory,tmp_path):
    blocked=tmp_path/'file';blocked.write_text('not-directory');sink=factory(blocked)
    until(lambda:sink.health.value==-1);assert not sink.record({'n':0})
    receipt=sink.close();assert not receipt['capture_complete'] and receipt['writer_health']==-1
    sink=factory(tmp_path/'limited',max_events=1,max_faults=1)
    try:
        until(lambda:sink.health.value==1)
        assert sink.record({'n':1});assert sink.record({'n':2})
        until(lambda:sink.processed_events.value==2)
    finally:receipt=sink.close()
    assert receipt['writer_health']==2 and not receipt['capture_complete']
