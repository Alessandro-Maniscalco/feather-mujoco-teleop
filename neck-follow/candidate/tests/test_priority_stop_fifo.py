"""Actual synchronous FIFO bytes, burst priority, ownership and torn publication."""
from dataclasses import replace
import multiprocessing as mp
import os
import queue
import signal
import threading
from types import SimpleNamespace

import pytest

from teleop_v2.actions import WireAction, encode_action, parse_action
from teleop_v2.atomic_queue import AtomicMessageTooLarge
from teleop_v2.domain import GenerationStamp
from teleop_v2.lifetime import register_owned_child
from teleop_v2.loopback import ActionSender, LoopbackTransport, control_poll_limit
from teleop_v2.priority_queue import PriorityFifo, PRIORITY_CAPACITY


def packet(serial):
    return encode_action(WireAction('stop', 'stop-'+str(serial), 'sim', 'operator', 'global',
        GenerationStamp('session', 0, 0, 'config', 'model', 0, 0), serial,
        1_000_000_000+serial, 'xr'))


def test_actual_sender_retains_distinct_stops_and_retries_without_producer_consumption():
    fifo = PriorityFifo()
    ordinary = queue.Queue(32)
    for _ in range(32):
        ordinary.put_nowait(b'blocked')
    flag = SimpleNamespace(is_set=lambda: False)
    send = ActionSender(ordinary, fifo, flag, flag)
    originals = [packet(i) for i in range(PRIORITY_CAPACITY)]
    try:
        for raw in originals:
            assert send(raw)
        assert not send(packet(99))
        assert fifo.receipt()['consumed'] == 0
        assert [fifo.get_nowait() for _ in originals] == originals
        with pytest.raises(queue.Empty):
            fifo.get_nowait()
        for _ in range(PRIORITY_CAPACITY):
            assert send(originals[0])
        assert [fifo.get_nowait() for _ in originals] == [originals[0]]*PRIORITY_CAPACITY
        receipt = fifo.receipt()
        assert receipt['published'] == receipt['consumed'] == 2*PRIORITY_CAPACITY
        assert receipt['slot_overwrites'] == receipt['pending'] == 0
        assert ordinary.qsize() == 32
    finally:
        fifo.close()


def test_all_synchronously_published_stops_drain_before_ordinary_with_shared32_bound():
    fifo = PriorityFifo()
    transport = LoopbackTransport.__new__(LoopbackTransport)
    transport.control_poll_limit = control_poll_limit(30_000_000)
    transport.control_handoff_capacity=32;transport.control_lane_policy=None
    transport.channels = {name: queue.Queue() for name in ('status', 'received_actions', 'received_acks',
        'received_left', 'received_right', 'capture', 'decoded')}
    transport.channels['received_stop'] = fifo
    events = [dict(kind='action', data=packet(i), parsed_action=parse_action(packet(i)),
                   participant_id='operator', received_ns=2_000_000_000+i, priority_stop=True)
              for i in range(PRIORITY_CAPACITY)]
    try:
        for event in events:
            fifo.put_nowait(event)
        for i in range(32):
            transport.channels['received_actions'].put_nowait(dict(kind='ordinary', serial=i))
            transport.channels['received_acks'].put_nowait(dict(kind='ack', serial=i))
        rows = transport.poll()
        assert rows[:PRIORITY_CAPACITY] == events
        assert len(rows) == 32
        assert sum(row['kind'] == 'ordinary' for row in rows) == 16
        assert sum(row['kind'] == 'ack' for row in rows) == 8
        assert fifo.receipt()['pending'] == fifo.receipt()['slot_overwrites'] == 0
    finally:
        fifo.close()


def test_ring_wrap_freezes_originals_and_oversize_refusal_keeps_last_complete_prefix():
    fifo = PriorityFifo()
    try:
        for cycle in range(20):
            original = dict(cycle=cycle, data=[cycle])
            fifo.put_nowait(original)
            original['data'][0] = -1
            with pytest.raises(AtomicMessageTooLarge):
                fifo.put_nowait(b'x'*5000)
            assert fifo.get_nowait() == dict(cycle=cycle, data=[cycle])
        assert fifo.receipt()['published'] == fifo.receipt()['consumed'] == 20
        assert fifo.receipt()['slot_overwrites'] == 0
    finally:
        fifo.close()


def test_gateway_writers_share_owned_producer_but_second_consumer_cannot_claim():
    fifo = PriorityFifo()
    errors = []
    published = []
    try:
        fifo.put_nowait(packet(0))
        assert fifo.get_nowait() == packet(0)
        def misuse():
            fifo.put_nowait(packet(1))
            published.append(True)
            try:
                fifo.get_nowait()
            except RuntimeError as error:
                errors.append(str(error))
        thread = threading.Thread(target=misuse)
        thread.start()
        thread.join(timeout=1)
        assert not thread.is_alive() and len(errors) == 1 and published == [True]
        assert fifo.get_nowait() == packet(1)
        assert fifo.receipt()['published'] == fifo.receipt()['consumed'] == 2
    finally:
        fifo.close()


def test_busy_writer_is_explicit_nonblocking_refusal_without_eviction():
    fifo = PriorityFifo()
    results = []
    try:
        fifo.put_nowait(packet(0))
        assert fifo._producer_claim.acquire(block=False)
        def attempt():
            try:
                fifo.put_nowait(packet(1))
            except queue.Full:
                results.append('Full')
        thread = threading.Thread(target=attempt)
        thread.start()
        thread.join(timeout=.2)
        assert not thread.is_alive() and results == ['Full']
        assert fifo.receipt()['published'] == 1 and fifo.receipt()['consumed'] == 0
        fifo._producer_claim.release()
        assert fifo.get_nowait() == packet(0)
    finally:
        fifo.close()


def unfinished_writer(fifo, ready):
    fifo.put_nowait(packet(0))
    # Controlled interruption at the real slot's odd-version state, before
    # the ring head commit. No partial body may become a published message.
    fifo._slots[1]._store(0, 1)
    ready.set()
    signal.pause()


def test_killed_writer_uncommitted_slot_is_invisible_and_cannot_transfer_owner():
    fifo = PriorityFifo()
    context = mp.get_context('spawn')
    ready = context.Event()
    process = context.Process(target=unfinished_writer, args=(fifo, ready))
    process.start()
    register_owned_child(process, 'controlled-priority-writer')
    try:
        assert ready.wait(3)
        process.kill()
        process.join(timeout=2)
        assert process.exitcode == -signal.SIGKILL
        assert fifo.get_nowait() == packet(0)
        with pytest.raises(queue.Empty):
            fifo.get_nowait()
        with pytest.raises(RuntimeError, match='one producer'):
            fifo.put_nowait(packet(1))
        assert fifo.receipt()['published'] == fifo.receipt()['consumed'] == 1
    finally:
        if process.is_alive():
            process.kill()
            process.join(timeout=2)
        fifo.close()


def test_partial_construction_unlinks_only_created_slots(monkeypatch):
    import teleop_v2.priority_queue as module
    original = module.LatestSharedSlot
    slots = []
    def create(*args):
        if len(slots) == 3:
            raise OSError('controlled slot allocation failure')
        slot = original(*args)
        slots.append(slot)
        return slot
    monkeypatch.setattr(module, 'LatestSharedSlot', create)
    with pytest.raises(OSError, match='allocation failure'):
        PriorityFifo()
    assert len(slots) == 3 and all(slot._closed for slot in slots)
