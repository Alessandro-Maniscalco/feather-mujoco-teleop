import asyncio
from dataclasses import replace
import queue
import struct
import threading

import pytest
from teleop_v2.actions import encode_action, encode_ack
from teleop_v2.control_batch import (encode_batch, decode_batch, parse_actions, parse_acks,
    take_queued, send_control, MAX_ITEMS, MAX_PACKET_BYTES, ACTION_TOPIC, ACK_TOPIC, LEGACY_ACTION_TOPIC, LEGACY_ACK_TOPIC)
from teleop_v2.control_publish_trace import ControlPublishTrace
from test_actions import ActionRig


def sample():
    r = ActionRig()
    action = r.action('focus', pressed=True, edge_generation=1, edge_source_ns=r.now)
    return r, action


def test_maximum_batch_keeps_every_original_byte_and_fits_reliable_datagram():
    items = tuple(bytes((i,)) * 1200 for i in range(12))
    packet = encode_batch(items)
    assert decode_batch(packet) == items
    assert len(packet) == MAX_PACKET_BYTES < 15 * 1024


@pytest.mark.parametrize('items', [[], [b'a'] * 13, [b''], [b'a' * 1201], [bytearray(b'a')], b'abc'])
def test_bad_outgoing_batch_refused(items):
    with pytest.raises(ValueError): encode_batch(items)


@pytest.mark.parametrize('raw', [b'', b'TCB1\0xx', b'TCB1\x09xx', b'TCB3\x01\0\x01a',b'TCB2\x0dxx',
    b'TCB1\x01\0\0x', b'TCB1\x01\x04\xb1' + b'a' * 1201,
    b'TCB1\x02\0\x01a', b'TCB1\x01\0\x02a', b'TCB1\x01\0\x01ab'])
def test_malformed_count_length_version_truncation_and_trailing_bytes_refused(raw):
    with pytest.raises(ValueError): decode_batch(raw)


def test_original_identity_order_and_freshness_survive_batching():
    r, first = sample()
    actions = [replace(first, action_id=str(i), sequence=first.sequence+i,
                       source_time_ns=first.source_time_ns+i) for i in range(8)]
    raw = [encode_action(a) for a in actions]
    parsed = parse_actions(encode_batch(raw), ACTION_TOPIC, 'operator')
    assert [p.raw for p in parsed] == raw
    assert [p.action for p in parsed] == actions
    # Packetization supplies no freshness grant: the unchanged dispatcher
    # still refuses original inputs after the 200ms lifetime.
    now = first.source_time_ns + 201_000_000
    for p in parsed:
        ack = r.dispatcher.dispatch_parsed(p, now, authenticated_participant='operator', proof=r.proof)
        assert ack is not None and not ack.accepted


def test_batch_rejects_wrong_owner_priority_and_malformed_member_before_any_delivery():
    r, first = sample()
    ordinary = encode_action(first)
    stop = encode_action(r.action('stop'))
    for items, owner in (([ordinary, stop], 'operator'), ([ordinary, b'{}'], 'operator'),
                         ([ordinary], 'intruder')):
        with pytest.raises(ValueError): parse_actions(encode_batch(items), ACTION_TOPIC, owner)
    assert parse_actions(stop, 'teleop.stop.v1', 'operator')[0].raw == stop
    assert parse_actions(ordinary, 'teleop.action.v1', 'operator')[0].raw == ordinary
    with pytest.raises(ValueError): parse_actions(ordinary, 'teleop.stop.v1', 'operator')
    with pytest.raises(ValueError): parse_actions(ordinary, 'unknown', 'operator')


def test_ack_batch_keeps_receipts_and_validates_every_member():
    r, a = sample()
    ack = r.send(a)
    raw = encode_ack(ack)
    assert parse_acks(encode_batch([raw] * 8), ACK_TOPIC) == (raw,) * 8
    assert parse_acks(raw, 'teleop.ack.v1') == (raw,)
    with pytest.raises(ValueError): parse_acks(encode_batch([raw, b'{}']), ACK_TOPIC)
    with pytest.raises(ValueError): parse_acks(raw, 'unknown')
    q = queue.Queue(32)
    q.put_nowait(ack)
    assert take_queued(q, acknowledgements=True) == (raw,)


def test_drain_is_finite_and_does_not_wait_for_another_message():
    q = queue.Queue(32)
    q.put_nowait(b'first')
    assert take_queued(q) == (b'first',)
    for i in range(32): q.put_nowait(str(i).encode())
    assert take_queued(q) == tuple(str(i).encode() for i in range(MAX_ITEMS))
    assert q.qsize() == 20
    assert take_queued(q, priority=True) == (b'12',)
    assert q.qsize() == 19


def test_legacy_eight_member_packets_remain_bounded_and_versions_cannot_be_confused():
    r,first=sample();raw=encode_action(first)
    legacy=b'TCB1'+bytes((8,))+b''.join(struct.pack('>H',len(raw))+raw for _ in range(8))
    assert len(parse_actions(legacy,LEGACY_ACTION_TOPIC,'operator'))==8
    with pytest.raises(ValueError):parse_actions(legacy,ACTION_TOPIC,'operator')
    with pytest.raises(ValueError):parse_actions(encode_batch([raw]),LEGACY_ACTION_TOPIC,'operator')
    ack=encode_ack(r.send(first));legacy_ack=b'TCB1'+b'\x01'+struct.pack('>H',len(ack))+ack
    assert parse_acks(legacy_ack,LEGACY_ACK_TOPIC)==(ack,)
    with pytest.raises(ValueError):parse_acks(legacy_ack,ACK_TOPIC)


def test_stalled_ordinary_publish_does_not_block_priority_sender():
    async def scenario():
        stalled = asyncio.Event()
        started = asyncio.Event()
        stop = threading.Event()
        trace = ControlPublishTrace()
        counts = {'actions_sent': 0, 'stops_sent': 0}
        failures = []
        ordinary, priority = queue.Queue(32), queue.Queue(1)
        for i in range(8): ordinary.put_nowait(bytes((i,)))
        priority.put_nowait(b'original-stop')
        delivered = []
        class Participant:
            async def publish_data(self, packet, *, reliable, topic):
                assert reliable
                if topic == ACTION_TOPIC:
                    started.set()
                    await stalled.wait()
                else:
                    delivered.append((packet, topic))
                    stop.set()
        participant = Participant()
        action_task = asyncio.create_task(send_control('send_actions', participant, ACTION_TOPIC, 'actions_sent',
            channel=ordinary, stop=stop, fault=None, counts=counts, rejected=failures.append, trace=trace))
        await asyncio.wait_for(started.wait(), 1)
        await send_control('send_stop', participant, 'teleop.stop.v1', 'stops_sent',
            channel=priority, stop=stop, fault=None, counts=counts, rejected=failures.append, trace=trace)
        assert delivered == [(b'original-stop', 'teleop.stop.v1')]
        assert counts == {'actions_sent': 0, 'stops_sent': 1}
        stalled.set()
        await action_task
        assert counts['actions_sent'] == 8 and not failures
        assert sorted(row[-1] for row in trace.rows) == [1, 8]
    asyncio.run(scenario())
