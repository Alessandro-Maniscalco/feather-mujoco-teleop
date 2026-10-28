import asyncio
from dataclasses import dataclass, replace
from types import SimpleNamespace

import pytest

from teleop_v2.media import Capture, CaptureRegistry, EyeGeometry, LatestOptionalSender


@dataclass(frozen=True)
class Ref:
    epoch: str
    frame_id: int
    profile_hash: str


IDENTITY = (1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.)


def capture(index=1, epoch="epoch", profile="profile"):
    return Capture(Ref(epoch, index, profile),
                   SimpleNamespace(earliest_ns=index*1_000_000, latest_ns=index*1_000_000),
                   "model", "mount", EyeGeometry(320, 240, 200., 210., 151., 117.),
                   EyeGeometry(320, 240, 205., 213., 161., 122.), IDENTITY, IDENTITY)


def test_exact_capture_registry_rejects_nearest_id_profile_and_old_epoch():
    registry = CaptureRegistry(capacity=2)
    registry.begin_epoch("epoch")
    for index in (1, 2, 3):
        registry.register(capture(index))
    assert len(registry) == 2
    assert registry.resolve(Ref("epoch", 1, "profile")) is None
    assert registry.resolve(Ref("epoch", 3, "wrong-profile")) is None
    assert registry.resolve(Ref("epoch", 3, "profile")).earliest_ns == 3_000_000
    registry.begin_epoch("replacement")
    assert registry.resolve(Ref("epoch", 3, "profile")) is None
    with pytest.raises(ValueError):
        registry.register(capture(4))
    registry.register(capture(1, epoch="replacement"))
    with pytest.raises(ValueError, match="new capture epoch"):
        registry.begin_epoch("epoch")


def test_repeated_capture_cannot_renew_age_and_regression_rejects():
    registry = CaptureRegistry()
    registry.begin_epoch("epoch")
    original = capture()
    registry.register(original)
    with pytest.raises(ValueError):
        registry.register(replace(original, source=SimpleNamespace(earliest_ns=900_000_000, latest_ns=900_000_000)))
    assert registry.resolve(original.reference) is original.source
    with pytest.raises(ValueError):
        registry.register(replace(capture(2), source=original.source))


def test_decoder_gate_never_infers_unknown_missing_or_mismatched_identity():
    import struct
    from teleop_v2.domain import FrameReference, SourceTime
    from teleop_v2.media import DecodedCaptureGate
    registry = CaptureRegistry()
    registry.begin_epoch("epoch")
    original = replace(capture(), reference=FrameReference("epoch", 1, "profile"),
                       source=SourceTime("plant", 123, 123, 999, 123))
    registry.register(original)
    gate = DecodedCaptureGate(registry, "epoch", "profile")
    assert gate.resolve(1, struct.pack(">Q", 123)) is original
    for frame_id, data in ((None, None), (1, None), (2, struct.pack(">Q", 123)),
                           (True, struct.pack(">Q", 123)), (1, b"123"), (1, struct.pack(">Q", 124))):
        assert gate.resolve(frame_id, data) is None
    assert DecodedCaptureGate(registry, "epoch", "other").resolve(1, struct.pack(">Q", 123)) is None
    registry.begin_epoch("new")
    assert gate.resolve(1, struct.pack(">Q", 123)) is None


def test_native_stream_epoch_change_requires_global_id_time_and_fixed_geometry():
    import struct
    from teleop_v2.domain import FrameReference, SourceTime
    from teleop_v2.media import CaptureStreamRegistry
    stream = CaptureStreamRegistry()
    def sample(epoch, index, ns):
        return replace(capture(index), reference=FrameReference(epoch, index, "profile"),
                       source=SourceTime("plant", ns, ns, 9999, ns))
    first, second = sample("first", 1, 100), sample("second", 2, 200)
    stream.register(first)
    assert stream.resolve(1, struct.pack(">Q", 100)) is first
    stream.register(second)
    assert stream.resolve(1, struct.pack(">Q", 100)) is None
    assert stream.resolve(2, struct.pack(">Q", 200)) is second
    assert stream.resolve(2, struct.pack(">Q", 100)) is None
    for invalid in (sample("first",3,300), sample("third",2,300), sample("third",3,200),
                    replace(sample("third",3,300), model_hash="new"),
                    replace(sample("third",3,300), left=EyeGeometry(320,240,210.,210.,151.,117.))):
        with pytest.raises(ValueError): stream.register(invalid)
        assert stream.resolve(2, struct.pack(">Q",200)) is second
    stream.register(sample("third",3,300))
    assert stream.resolve(2, struct.pack(">Q",200)) is None


def test_asymmetric_eye_projection_and_crop_resize_use_independent_oracle():
    left, right = capture().left, capture().right
    # Independent hand-computed pinhole projection at x=.2,y=-.1,z=2.
    assert left.project((.2, -.1, 2.)) == pytest.approx((171., 106.5))
    assert right.project((.2, -.1, 2.)) == pytest.approx((181.5, 111.35))
    resized = left.crop_resize(20, 10, 200, 150, 400, 300)
    assert resized.project((.2, -.1, 2.)) == pytest.approx(((171-20)*2, (106.5-10)*2))


def test_missing_mount_reflection_and_nonfinite_capture_pose_reject():
    original = capture()
    reflection = (-1.,)+IDENTITY[1:]
    for changes in ({"mount_hash": ""}, {"left_world": reflection}, {"right_world": (float("nan"),)+IDENTITY[1:]}):
        with pytest.raises(ValueError):
            replace(original, **changes)


def test_blocked_optional_sender_preserves_pixel_progress_latest_item_and_bounded_close():
    async def scenario():
        blocked, entered = asyncio.Event(), asyncio.Event()
        delivered = []
        async def send(value):
            entered.set()
            await blocked.wait()
            delivered.append(value)
        sender = LatestOptionalSender(send, timeout_s=10)
        sender.start()
        sender.offer((0, "original-time"))
        await entered.wait()
        pixels = []
        for frame_id in range(1, 101):
            pixels.append(frame_id)
            sender.offer((frame_id, "original-time"))
            await asyncio.sleep(0)
        assert pixels == list(range(1, 101))
        assert sender.queue.qsize() == 1 and sender.superseded == 99
        assert sender.queue.get_nowait() == (100, "original-time")
        assert not delivered
        await asyncio.wait_for(sender.close(), .1)
    asyncio.run(scenario())


def test_optional_sender_ignoring_cancellation_cannot_hang_owner_shutdown():
    async def scenario():
        entered, release = asyncio.Event(), asyncio.Event()
        async def stubborn_send(value):
            entered.set()
            try:
                await release.wait()
            except asyncio.CancelledError:
                await release.wait()
        sender = LatestOptionalSender(stubborn_send, timeout_s=10)
        sender.start()
        sender.offer("immutable")
        await entered.wait()
        try:
            with pytest.raises(RuntimeError, match="ignored cancellation"):
                await asyncio.wait_for(sender.close(timeout_s=.01), .1)
        finally:
            release.set()
            await asyncio.gather(sender._task, return_exceptions=True)
    asyncio.run(scenario())
