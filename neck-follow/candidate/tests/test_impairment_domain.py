"""Application injection through production intent parser/domain, fake clock.

These are policy regressions, not MuJoCo braking or physical WAN evidence.
"""
import pytest

from teleop_v2.domain import Observation
from teleop_v2.impairment import ApplicationImpairment, Envelope, MS, N4_WINDOWS_MS
from teleop_v2.transport import ClockProof, WireIntent, decode_intent, encode_intent, to_domain_intent
from test_domain import Rig, POSE


def wire(rig, sequence=1):
    stamp, shown = rig.s.stamp("left"), rig.frame
    return WireIntent("sim", stamp.session_epoch, "operator", "left", stamp.grab_generation,
        stamp.stop_generation, sequence, rig.now, "xr", stamp.config_hash, stamp.model_hash,
        stamp.scene_revision, stamp.calibration_revision, POSE.position, POSE.orientation,
        shown.reference.epoch, shown.reference.frame_id, shown.reference.profile_hash,
        shown.presented_ns, shown.valid_until_ns)


def receive(payload, now, proof):
    return to_domain_intent(decode_intent(payload), proof, now,
                           expected_robot_id="sim", authenticated_participant="operator")


@pytest.mark.parametrize("index,age_ms,accepted", ((0,199,True),(1,200,False),(2,201,False)))
def test_n3_original_wire_source_age_admission(index, age_ms, accepted):
    rig = Rig()
    rig.acquire()
    original = rig.now
    schedule = ApplicationImpairment("N3")
    proof = ClockProof("xr", 0, 0, original, original+60_000*MS, 0)
    packets = {}
    for sequence in range(3):
        packet = encode_intent(wire(rig, sequence))
        packets[sequence] = packet
        schedule.offer(Envelope(packet,"intent","left",sequence,original), original)
    delivered = schedule.drain(original+age_ms*MS)[-1]
    assert delivered.envelope.payload == packets[index]
    rig.refresh(delivered.due_ns)
    intent = receive(delivered.envelope.payload, rig.now, proof)
    assert intent.source.original_ns == original
    assert rig.s.submit_intent(intent, rig.now) is accepted


@pytest.mark.parametrize("index,age_ms,accepted", ((0,249,True),(1,250,True),(2,251,False)))
def test_n3_feedback_inclusive_age_preserves_original_measured_sample(index, age_ms, accepted):
    rig = Rig()
    original = rig.now+1
    schedule = ApplicationImpairment("N3")
    for sequence in range(3):
        schedule.offer(Envelope(b"immutable measured fields", "feedback", "left", sequence, original), original)
    delivered = schedule.drain(original+age_ms*MS)[-1]
    observation = Observation("left", 100+index, (rig.time(original),)*3, (0.,0.), (0.,0.), (0.,0.))
    assert rig.s.observe(observation, delivered.due_ns) is accepted


@pytest.mark.parametrize("index,age_ms,accepted", ((0,499,True),(1,500,False),(2,501,False)))
def test_n3_video_uses_original_capture_not_late_delivery(index, age_ms, accepted):
    rig = Rig()
    rig.acquire()
    original_frame, original = rig.frame, rig.now
    schedule = ApplicationImpairment("N3")
    for sequence in range(3):
        schedule.offer(Envelope(b"immutable capture identity", "video", "shared", sequence, original), original)
    delivery = schedule.drain(original+age_ms*MS)[-1]
    rig.refresh(delivery.due_ns, frame=False)
    assert rig.s.submit_intent(rig.intent(frame=original_frame), rig.now) is accepted


def test_n2_production_receiver_accepts_only_advancing_original_sequence():
    rig = Rig()
    rig.acquire()
    start = rig.now
    proof = ClockProof("xr", 0, 0, start, start+60_000*MS, 0)
    schedule = ApplicationImpairment("N2", capacity=4096)
    originals = {}
    for sequence in range(200):
        rig.now = start+sequence*MS
        packet = encode_intent(wire(rig, sequence))
        originals[sequence] = packet
        schedule.offer(Envelope(packet,"intent","left",sequence,rig.now),rig.now)
    rig.now = start
    admitted = []
    for delivery in schedule.drain(start+1000*MS):
        if delivery.due_ns > rig.now:
            rig.refresh(delivery.due_ns)
        packet = delivery.envelope.payload
        decoded = decode_intent(packet)
        assert packet == originals[decoded.sequence]
        if rig.s.submit_intent(receive(packet, rig.now, proof), rig.now):
            admitted.append(decoded.sequence)
    assert admitted == sorted(set(admitted))
    assert rig.s.channels["left"].latest.sequence == 199
    assert schedule.counts["profile_drops"] == 10 and schedule.counts["duplicates"] == 2


@pytest.mark.parametrize("window", N4_WINDOWS_MS)
def test_n4_reconnect_rejects_original_queued_epoch_and_held_grip(window):
    rig = Rig()
    start_ms, duration_ms = window
    rig.refresh(max(rig.now+1, start_ms*MS))
    rig.rest()
    rig.acquire()
    original_ns = rig.now
    original = encode_intent(wire(rig))
    schedule = ApplicationImpairment("N4")
    schedule.offer(Envelope(original,"intent","left",1,original_ns),original_ns)
    assert rig.s.disconnect("session-1", rig.now)
    assert rig.s.connect("operator", "session-2", rig.now, authenticated=True)
    for channel in ("left", "right"):
        rig.s.set_tracking(channel, True, rig.now)
    assert not rig.s.calibrate("operator", "session-2", rig.now)
    assert rig.s.channels["left"].release_required
    due = (start_ms+duration_ms)*MS
    delivery, = schedule.drain(due)
    assert delivery.envelope.payload == original
    proof = ClockProof("xr", 0, 0, original_ns, original_ns+60_000*MS, 0)
    rig.refresh(due)
    assert not rig.s.submit_intent(receive(delivery.envelope.payload, due, proof), due)
    assert rig.s.channels["left"].latest is None
    assert not rig.s.channels["left"].grabbed
