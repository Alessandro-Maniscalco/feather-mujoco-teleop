"""Finite reliable-control packetization; no new clocks or message authority.

Only already queued ordinary actions/ACKs are grouped. Each original <=1200
byte wire message survives unchanged and still receives individual validation
and acknowledgement. Stop uses its existing independent singleton sender.
"""
import asyncio
import queue
import struct
import time

from .actions import MAX_ACTION_BYTES, encode_ack, decode_ack, parse_action, priority_action

MAX_ITEMS = 12
MAGIC = b'TCB2'
MAX_PACKET_BYTES = len(MAGIC) + 1 + MAX_ITEMS * (2 + MAX_ACTION_BYTES)
ACTION_TOPIC = 'teleop.action-batch.v2'
ACK_TOPIC = 'teleop.ack-batch.v2'
LEGACY_ACTION_TOPIC = 'teleop.action-batch.v1'
LEGACY_ACK_TOPIC = 'teleop.ack-batch.v1'


def encode_batch(items):
    if type(items) not in (list, tuple) or not 1 <= len(items) <= MAX_ITEMS:
        raise ValueError('control_batch_count')
    parts = [MAGIC, bytes((len(items),))]
    for raw in items:
        if type(raw) is not bytes or not 0 < len(raw) <= MAX_ACTION_BYTES:
            raise ValueError('control_batch_item_size')
        parts.extend((struct.pack('>H', len(raw)), raw))
    return b''.join(parts)


def decode_batch(raw):
    if (type(raw) is not bytes or not 8 <= len(raw) <= MAX_PACKET_BYTES
            or raw[:4] not in (b'TCB1',MAGIC)or not 1 <= raw[4] <= (8 if raw[:4]==b'TCB1'else MAX_ITEMS)):
        raise ValueError('control_batch_header')
    offset = 5
    items = []
    for _ in range(raw[4]):
        if offset + 2 > len(raw):
            raise ValueError('control_batch_truncated')
        size = struct.unpack_from('>H', raw, offset)[0]
        offset += 2
        if not 0 < size <= MAX_ACTION_BYTES or offset + size > len(raw):
            raise ValueError('control_batch_item_size')
        items.append(raw[offset:offset + size])
        offset += size
    if offset != len(raw):
        raise ValueError('control_batch_trailing')
    return tuple(items)


def take_queued(channel, *, acknowledgements=False, priority=False):
    """At most twelve complete nonblocking reads; never wait to fill a batch."""
    items = [channel.get_nowait()]
    if not priority:
        for _ in range(MAX_ITEMS - 1):
            try:
                items.append(channel.get_nowait())
            except queue.Empty:
                break
    return tuple(encode_ack(item) if acknowledgements and type(item) is not bytes else item
                 for item in items)


def parse_actions(raw, topic, participant):
    if topic not in (ACTION_TOPIC, LEGACY_ACTION_TOPIC, 'teleop.action.v1', 'teleop.stop.v1'):
        raise ValueError('control_action_topic')
    batched=topic in(ACTION_TOPIC,LEGACY_ACTION_TOPIC)
    if batched and raw[:4]!=(MAGIC if topic==ACTION_TOPIC else b'TCB1'):raise ValueError('control_action_version')
    items = decode_batch(raw) if batched else (raw,)
    parsed = tuple(parse_action(item) for item in items)
    for item in parsed:
        if (item.action.participant_id != participant or
                priority_action(item.action) != (topic == 'teleop.stop.v1')):
            raise ValueError('action identity/priority topic')
    return parsed


def parse_acks(raw, topic):
    if topic not in (ACK_TOPIC, LEGACY_ACK_TOPIC, 'teleop.ack.v1'):
        raise ValueError('control_ack_topic')
    batched=topic in(ACK_TOPIC,LEGACY_ACK_TOPIC)
    if batched and raw[:4]!=(MAGIC if topic==ACK_TOPIC else b'TCB1'):raise ValueError('control_ack_version')
    items = decode_batch(raw) if batched else (raw,)
    for item in items:
        decode_ack(item)
    return items


async def send_control(name, participant, topic, counter, *, channel, stop,
                       fault, counts, rejected, trace, delivery=None):
    empty_polls = 0
    priority = name == 'send_stop'
    while not stop.is_set():
        try:
            items = take_queued(channel, acknowledgements=name == 'send_acks', priority=priority)
        except queue.Empty:
            empty_polls += 1
            await asyncio.sleep(.002)
            continue
        dequeued_ns = time.monotonic_ns()
        queued = channel.qsize()
        started_ns = None
        success = False
        packet = b''
        try:
            while fault is not None and fault.is_set():
                await asyncio.sleep(.01)
            packet = items[0] if priority else encode_batch(items)
            started_ns = time.monotonic_ns()
            if delivery is None:
                await participant.publish_data(packet, reliable=True, topic=topic)
            elif delivery(packet,topic) is not True:
                raise ValueError('owned_control_delivery_refused')
            counts[counter] += len(items)
            success = True
        except Exception:
            rejected(counter + '_publish_failed')
        finally:
            trace.record(name if delivery is None else 'local_'+name, dequeued_ns, started_ns, time.monotonic_ns(), queued,
                         len(packet), empty_polls, success, len(items), packet=packet)
            empty_polls = 0
        if delivery is not None:
            # SDK await already yields. Local delivery must let the existing
            # independent Stop/media tasks run between bounded packets too.
            await asyncio.sleep(0)
