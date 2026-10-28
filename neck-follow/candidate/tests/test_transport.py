import asyncio
from dataclasses import replace
import json
from types import SimpleNamespace

import pytest

from teleop_v2.transport import (CallbackGeneration, ClockProof, LiveKitOwner, WireIntent,
                                 decode_intent, encode_intent, to_domain_intent)


def message():
    return WireIntent("mujoco", "session", "operator", "left", 4, 2, 31, 100_000_000,
                      "source-clock", "config", "model", 5, 6, (.1, .2, .3), (0., 0., 0., 1.),
                      "capture-epoch", 7, "stereo-profile", 110_000_000, 210_000_000)


def test_owned_intent_receipt_keeps_original_bytes_and_requires_current_owner_checks():
    import pickle
    from teleop_v2.transport import ParsedIntent, intent_from_owned_event
    raw = encode_intent(message())
    original = ParsedIntent(raw)
    event = pickle.loads(pickle.dumps({"data":raw, "parsed_intent":original},protocol=5))
    wire = intent_from_owned_event(event)
    assert wire == decode_intent(raw) and event["parsed_intent"].raw == raw
    proof = ClockProof("source-clock",0,0,100_000_000,500_000_000,0)
    converted = to_domain_intent(wire,proof,300_000_000,
        expected_robot_id="mujoco",authenticated_participant="operator")
    assert converted.source.original == converted.source.earliest_ns == 100_000_000
    assert converted.source.upper_age(300_000_000) == 200_000_000
    assert converted.presented_frame.presented_ns == 110_000_000
    for now,sender in [(500_000_001,"operator"),(120_000_000,"forged")]:
        with pytest.raises(ValueError):
            to_domain_intent(wire,proof,now,expected_robot_id="mujoco",authenticated_participant=sender)


@pytest.mark.parametrize("raw", [b'{}',b' '*1201,bytearray(b'{}'),b'{"sequence":1,"sequence":2}',b'{"sequence":NaN}'])
def test_owned_intent_receipt_always_parses_external_bytes(raw):
    from teleop_v2.transport import ParsedIntent
    with pytest.raises(ValueError):ParsedIntent(raw)


@pytest.mark.parametrize("mutation", ["missing", "raw_changed", "wire_only", "mutable_raw", "subclass"])
def test_owner_intent_handoff_rejects_wrong_receipt_binding(mutation):
    from teleop_v2.transport import ParsedIntent, intent_from_owned_event
    raw=encode_intent(message());event={"data":raw,"parsed_intent":ParsedIntent(raw)}
    if mutation=="missing":event.pop("parsed_intent")
    if mutation=="raw_changed":event["data"]=encode_intent(replace(message(),sequence=32))
    if mutation=="wire_only":event["parsed_intent"]=message()
    if mutation=="mutable_raw":event["data"]=bytearray(raw)
    if mutation=="subclass":
        class ChildReceipt(ParsedIntent):pass
        event["parsed_intent"]=ChildReceipt(raw)
    with pytest.raises(ValueError,match="parse receipt"):intent_from_owned_event(event)


def test_roundtrip_preserves_original_time_and_all_generations():
    msg = message()
    encoded = encode_intent(msg)
    assert len(encoded) <= 1200
    assert decode_intent(encoded) == msg
    assert decode_intent(encoded).source_time_ns == 100_000_000


def test_clock_exchange_uses_offset_interval_not_half_rtt_and_preserves_original():
    proof = ClockProof.from_exchange("source-clock", 100, 80, 90, 150,
                                    lifetime_ns=1000, drift_ppm=0)
    # Unknown asymmetric one-way delays give [20,60], not an inferred 40.
    source = proof.map(100, 200)
    assert (source.earliest_ns, source.latest_ns, source.original_ns) == (120, 160, 100)
    with pytest.raises(ValueError, match="expired"):
        proof.map(100, 1151)
    with pytest.raises(ValueError, match="future"):
        proof.map(190, 200)


def test_clock_renewal_bounds_historical_edges_and_future_deadlines():
    proof = ClockProof("source", 0, 0, 10_000_000_000, 20_000_000_000, 100)
    old = proof.map(8_000_000_000, 10_000_000_000)
    assert old.earliest_ns <= 7_999_800_000
    assert old.latest_ns >= 8_000_200_000
    assert old.original_ns == 8_000_000_000
    lower, upper = proof.bounds(12_000_000_000, 10_000_000_000)
    assert lower <= 11_999_800_000 and upper >= 12_000_200_000
    exchange = ClockProof.from_exchange("source", 1_000_000_000, 1_010_000_000,
        1_020_000_000, 1_100_000_000, lifetime_ns=1_000_000_000, drift_ppm=100)
    assert exchange.offset_lower_ns == -10_010_000
    assert exchange.offset_upper_ns == 80_010_000


def test_wire_domain_boundary_requires_authenticated_identity_and_matching_clock():
    original = message()
    proof = ClockProof("source-clock", 1_000_000, 2_000_000, 120_000_000, 500_000_000, drift_ppm=0)
    intent = to_domain_intent(decode_intent(encode_intent(original)), proof, 130_000_000,
                              expected_robot_id="mujoco", authenticated_participant="operator")
    assert intent.source.original_ns == original.source_time_ns
    assert intent.source.earliest_ns == 101_000_000
    assert intent.presented_frame.presented_ns == 111_000_000
    assert intent.presented_frame.valid_until_ns == 211_000_000
    assert intent.stamp.stop_generation == 2 and intent.stamp.grab_generation == 4
    for changes in ({"participant_id": "forged"}, {"robot_id": "physical"}, {"clock_epoch": "retired"}):
        with pytest.raises(ValueError):
            to_domain_intent(replace(original, **changes), proof, 130_000_000,
                             expected_robot_id="mujoco", authenticated_participant="operator")


@pytest.mark.parametrize("mutation", ["model", "frame", "owner", "robot", "missing_model"])
def test_production_wire_and_domain_admission_reject_identity_and_capture_mismatches(mutation):
    from teleop_v2.domain import FrameReference, Observation, PresentedFrame, SourceTime, Supervisor
    from teleop_v2.mapping import Pose
    from teleop_v2.media import Capture, CaptureRegistry, EyeGeometry
    now = 1_000_000_000
    reference = FrameReference("capture", 1, "profile")
    capture_time = SourceTime("plant", now, now, now+1_000_000_000)
    registry = CaptureRegistry()
    registry.begin_epoch("capture")
    transform = (1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.)
    eye = EyeGeometry(320, 240, 200, 200, 160, 120)
    registry.register(Capture(reference, capture_time, "model", "mount", eye, eye, transform, transform))
    supervisor = Supervisor(robot_id="sim", config_hash="config", model_hash="model",
                            source_clock_epoch="xr", plant_clock_epoch="plant", resolve_capture=registry.resolve)
    assert supervisor.connect("operator", "session", now, authenticated=True)
    for channel in ("left", "right"):
        supervisor.set_tracking(channel, True, now)
        assert supervisor.observe(Observation(channel, 1, (capture_time,)*3, (0.,), (0.,), (0.,)), now)
        assert supervisor.mark_rest(channel, 1, now, braking_reference_complete=True)
        assert supervisor.grip(channel, False, "operator", "session", now)
    shown = PresentedFrame(reference, now, now+100_000_000)
    assert supervisor.present(shown, "operator", "session", now)
    assert supervisor.calibrate("operator", "session", now)
    assert supervisor.grip("left", True, "operator", "session", now)
    anchor = Pose((.4, -.2, .8), (0., 0., 0., 1.))
    ack = supervisor.begin_grab("left", "begin", "operator", supervisor.stamp("left"), anchor, 1, now,
                                geometry_qualified=True)
    assert ack is not None
    stamp = supervisor.stamp("left")
    msg = WireIntent("sim", "session", "operator", "left", stamp.grab_generation, stamp.stop_generation,
                     1, now, "xr", "config", "model", stamp.scene_revision, stamp.calibration_revision,
                     anchor.position, anchor.orientation, "capture", 1, "profile", now, now+100_000_000)
    proof = ClockProof("xr", 0, 0, now, now+1_000_000_000, 0)
    assert supervisor.submit_intent(to_domain_intent(decode_intent(encode_intent(msg)), proof, now,
                expected_robot_id="sim", authenticated_participant="operator"), now)
    msg = replace(msg, sequence=2, source_time_ns=now+1)
    if mutation == "missing_model":
        obj = json.loads(encode_intent(msg))
        del obj["model_hash"]
        with pytest.raises(ValueError):
            decode_intent(json.dumps(obj).encode())
        return
    msg = replace(msg, **{"model": {"model_hash": "wrong"}, "frame": {"frame_id": 999},
                         "owner": {"participant_id": "untrusted"}, "robot": {"robot_id": "physical"}}[mutation])
    decoded = decode_intent(encode_intent(msg))
    if mutation in ("owner", "robot"):
        with pytest.raises(ValueError):
            to_domain_intent(decoded, proof, now+1, expected_robot_id="sim", authenticated_participant="operator")
    else:
        invalid = to_domain_intent(decoded, proof, now+1, expected_robot_id="sim", authenticated_participant="operator")
        assert not supervisor.submit_intent(invalid, now+1)


@pytest.mark.parametrize("mutation", [
    lambda d: d.update(sequence=True),
    lambda d: d.update(source_time_ns=-1),
    lambda d: d.update(version=2),
    lambda d: d.update(channel="hardware"),
    lambda d: d.update(unexpected="ignored would be unsafe"),
    lambda d: d["goal"].update(position=[float("nan"), 0, 0]),
    lambda d: d["goal"].update(position=[10**400, 0, 0]),
    lambda d: d["goal"].update(orientation=[0, 0, 0, 2]),
    lambda d: d["presented_frame"]["reference"].update(frame_id="7"),
    lambda d: d["presented_frame"].update(valid_until_ns=1),
])
def test_adversarial_packets_reject(mutation):
    obj = json.loads(encode_intent(message()))
    mutation(obj)
    with pytest.raises(ValueError):
        decode_intent(json.dumps(obj).encode())


def test_duplicate_fields_oversize_and_bad_utf8_reject():
    for raw in (b'{"sequence":1,"sequence":2}', b" "*1201, b"\xff"):
        with pytest.raises(ValueError):
            decode_intent(raw)


def test_retired_room_and_same_room_stream_callbacks_cannot_mutate_new_session():
    room, stream = CallbackGeneration(), CallbackGeneration()
    old_room, old_stream = room.acquire(), stream.acquire()
    stream.retire()
    new_stream = stream.acquire()
    assert room.current(old_room) and not stream.current(old_stream) and stream.current(new_stream)
    room.retire()
    new_room = room.acquire()
    assert not room.current(old_room) and room.current(new_room)


def test_teardown_retires_callbacks_before_await_and_releases_handles_once():
    async def scenario():
        events = []
        class Handle:
            def dispose(self):
                events.append("dispose")
        class Room:
            _ffi_handle = Handle()
            _local_participant = None
            remote_participants = {}
            async def disconnect(self):
                assert not owner.callbacks.current(generation)
                events.append("disconnect")
        owner = LiveKitOwner(Room())
        generation = owner.callbacks.generation
        await owner.close()
        await owner.close()
        assert events == ["disconnect", "dispose"]
    asyncio.run(scenario())


def test_stalled_disconnect_has_bounded_failure_and_does_not_drop_in_use_handle():
    async def scenario():
        dropped = []
        class Room:
            _ffi_handle = SimpleNamespace(dispose=lambda: dropped.append(True))
            _local_participant = None
            remote_participants = {}
            async def disconnect(self):
                await asyncio.Event().wait()
        owner = LiveKitOwner(Room(), timeout_s=.01)
        with pytest.raises(RuntimeError, match="bounded teardown incomplete"):
            await asyncio.wait_for(owner.close(), .1)
        assert not dropped
    asyncio.run(scenario())
def test_identity_native_string_checks_preserve_exact_old_ascii_contract():
    from teleop_v2.transport import _identity
    values = [chr(i) for i in range(256)] + ["", "a"*128, "a"*129, "a b", "\u200b", "\U0001f680", None, 5]
    for value in values:
        valid = isinstance(value,str) and 1 <= len(value) <= 128 and all(33 <= ord(c) <= 126 for c in value)
        if valid:
            assert _identity(value,"test") == value
        else:
            with pytest.raises(ValueError): _identity(value,"test")
