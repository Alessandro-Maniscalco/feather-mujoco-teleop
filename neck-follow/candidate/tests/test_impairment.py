from dataclasses import replace

import pytest

from teleop_v2.impairment import ApplicationImpairment, EDGE_AGES_MS, Envelope, MS, N4_WINDOWS_MS
from teleop_v2.transport import decode_intent, encode_intent
from test_transport import message


def test_n0_wire_payload_identity_source_and_sequence_are_unchanged():
    wire = message()
    payload = encode_intent(wire)
    item = Envelope(payload, "intent", "left", wire.sequence, wire.source_time_ns)
    schedule = ApplicationImpairment("N0")
    schedule.offer(item, wire.source_time_ns+1)
    delivered = schedule.drain(wire.source_time_ns+1)
    assert len(delivered) == 1
    assert delivered[0].envelope.payload is payload
    assert decode_intent(delivered[0].envelope.payload) == wire


@pytest.mark.parametrize("kind", ("intent", "feedback", "video"))
def test_n3_exact_conservative_source_boundaries(kind):
    schedule = ApplicationImpairment("N3")
    for index, age in enumerate(EDGE_AGES_MS[kind]):
        item = Envelope(b"original", kind, "left", index, MS)
        schedule.offer(item, MS)
        assert schedule.drain((age+1)*MS-1) == []
        delivery, = schedule.drain((age+1)*MS)
        assert delivery.envelope is item
        assert delivery.due_ns-item.mapped_source_ns == age*MS


def test_n1_seeded_schedule_is_reproducible_with_original_bytes_and_bounded_delay():
    runs = []
    for _ in range(2):
        schedule = ApplicationImpairment("N1", seed=91, capacity=4096)
        for index in range(2000):
            schedule.offer(Envelope(str(index).encode(), "intent", "left", index, 0), 0)
        rows = schedule.drain(100*MS)
        assert all(20*MS <= row.due_ns <= 60*MS for row in rows)
        assert 0 < schedule.counts["profile_drops"] < 60
        runs.append([(row.envelope.sequence, row.due_ns) for row in rows])
    assert runs[0] == runs[1]


def test_n2_loss_duplicate_and_reorder_keep_original_envelopes():
    schedule = ApplicationImpairment("N2", capacity=4096)
    originals = {}
    for index in range(200):
        item = Envelope(str(index).encode(), "intent", "left", index, index*MS)
        originals[index] = item
        schedule.offer(item, index*MS)
    rows = schedule.drain(1000*MS)
    assert schedule.counts["profile_drops"] == 10
    assert schedule.counts["duplicates"] == 2
    sequences = [row.envelope.sequence for row in rows]
    assert any(a > b for a, b in zip(sequences, sequences[1:]))
    assert all(row.envelope is originals[row.envelope.sequence] for row in rows)


def test_n4_all_stalls_and_outages_release_original_old_packets_without_restamp():
    schedule = ApplicationImpairment("N4")
    for index, (start_ms, duration_ms) in enumerate(N4_WINDOWS_MS):
        item = Envelope(b"original", "intent", "left", index, start_ms*MS)
        schedule.offer(item, start_ms*MS)
        assert not schedule.drain((start_ms+duration_ms)*MS-1)
        delivery, = schedule.drain((start_ms+duration_ms)*MS)
        assert delivery.envelope is item
        assert delivery.due_ns-item.mapped_source_ns == duration_ms*MS


def test_capacity_exhaustion_is_explicit_and_never_unbounded():
    schedule = ApplicationImpairment("N4", capacity=2, max_bytes=10)
    item = Envelope(b"012345", "intent", "left", 1, 1000*MS)
    assert schedule.offer(item, 1000*MS)
    assert not schedule.offer(replace(item, sequence=2), 1000*MS)
    assert schedule.receipt()["pending"] == 1
    assert schedule.counts["capacity_drops"] == 1
    with pytest.raises(ValueError):
        schedule.offer(replace(item, mapped_source_ns=1001*MS), 1000*MS)
