"""Bounded intent wire format and explicit ownership for the pinned LiveKit SDK.

This module never imports a plant, camera owner or hardware SDK. Connection is
not authority: decoded messages still require domain admission and clock proof.
"""
from __future__ import annotations

import asyncio
import json
import math
import os
from dataclasses import dataclass, field
from typing import Any

MAX_PACKET_BYTES = 1200
_IDENTITY_FIELDS = ("robot_id", "session_epoch", "participant_id", "clock_epoch", "config_hash", "model_hash")
_COUNTER_FIELDS = ("grab_generation", "stop_generation", "sequence", "source_time_ns", "scene_revision", "calibration_revision")
_INTENT_KEYS = {"version", "kind", "channel", "goal", "presented_frame", *_IDENTITY_FIELDS, *_COUNTER_FIELDS}


def _integer(value: Any, name: str) -> int:
    if type(value) is not int or not 0 <= value <= 2**63 - 1:
        raise ValueError(f"invalid {name}")
    return value


def _identity(value: Any, name: str) -> str:
    if (not isinstance(value, str) or not 1 <= len(value) <= 128
            or not str.isascii(value) or not str.isprintable(value) or " " in value):
        raise ValueError(f"invalid {name}")
    return value


def _exact(value: Any, keys: set[str], name: str) -> dict:
    if not isinstance(value, dict) or set(value) != keys:
        raise ValueError(f"invalid {name} fields")
    return value


def _unique_object(pairs: list[tuple[str, Any]]) -> dict:
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate field: {key}")
        result[key] = value
    return result


def _vector(value: Any, size: int, name: str) -> tuple[float, ...]:
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ValueError(f"invalid {name}")
    if any(type(x) not in (int, float) for x in value):
        raise ValueError(f"nonfinite {name}")
    try:
        converted = tuple(float(x) for x in value)
    except OverflowError as error:
        raise ValueError(f"nonfinite {name}") from error
    if not all(math.isfinite(x) for x in converted):
        raise ValueError(f"nonfinite {name}")
    return converted


@dataclass(frozen=True)
class WireIntent:
    robot_id: str
    session_epoch: str
    participant_id: str
    channel: str
    grab_generation: int
    stop_generation: int
    sequence: int
    source_time_ns: int
    clock_epoch: str
    config_hash: str
    model_hash: str
    scene_revision: int
    calibration_revision: int
    position: tuple[float, ...]
    orientation: tuple[float, ...]
    frame_epoch: str
    frame_id: int
    profile_hash: str
    presented_ns: int
    presentation_valid_until_ns: int
    state_binding: tuple[int, int, int] | None = None


@dataclass(frozen=True)
class ParsedIntent:
    """Strict parse receipt for owned local IPC only, never wire authority.

    External bytes are parsed at construction. Current authenticated sender,
    clock proof, original age and every domain fence remain owner decisions.
    Only the owned transport process may serialize this internal object.
    """
    raw: bytes
    wire: WireIntent = field(init=False)

    def __post_init__(self):
        if type(self.raw) is not bytes:
            raise ValueError("external intent bytes required")
        object.__setattr__(self, "wire", decode_intent(self.raw))


def intent_from_owned_event(event):
    """Require the original byte binding on an already trusted local event."""
    receipt = event.get("parsed_intent")
    if (type(receipt) is not ParsedIntent or type(receipt.wire) is not WireIntent
            or type(event.get("data")) is not bytes or receipt.raw != event["data"]):
        raise ValueError("owned intent parse receipt required")
    return receipt.wire


@dataclass(frozen=True)
class ClockProof:
    """Bound source-to-executor offset without assuming symmetric delay.

    The caller authenticates the exchange/epoch. A four-timestamp exchange
    yields local_sent-source_received <= offset <= local_received-source_sent.
    Finite drift widens this bound until its explicit proof expiry.
    """
    clock_epoch: str
    offset_lower_ns: int
    offset_upper_ns: int
    established_ns: int
    expires_ns: int
    drift_ppm: int = 100

    def __post_init__(self) -> None:
        _identity(self.clock_epoch, "clock epoch")
        for name in ("established_ns", "expires_ns", "drift_ppm"):
            _integer(getattr(self, name), name)
        if (type(self.offset_lower_ns) is not int or type(self.offset_upper_ns) is not int
                or self.offset_lower_ns > self.offset_upper_ns or self.expires_ns < self.established_ns
                or self.drift_ppm > 10000):
            raise ValueError("invalid clock proof")

    @classmethod
    def from_exchange(cls, epoch: str, local_sent: int, source_received: int,
                      source_sent: int, local_received: int, *, lifetime_ns: int, drift_ppm: int = 100):
        for value in (local_sent, source_received, source_sent, local_received, lifetime_ns):
            _integer(value, "exchange time")
        if source_sent < source_received or local_received < local_sent or lifetime_ns == 0:
            raise ValueError("regressing clock exchange")
        _integer(drift_ppm, "clock drift")
        if drift_ppm > 10000:
            raise ValueError("invalid clock drift")
        exchange_drift = ((local_received-local_sent)*drift_ppm+999999)//1000000
        return cls(epoch, local_sent-source_received-exchange_drift, local_received-source_sent+exchange_drift,
                   local_received, local_received+lifetime_ns, drift_ppm)

    def refine(self, previous: ClockProof | None) -> ClockProof:
        """Retain valid offset knowledge across genuine same-epoch exchanges.

        Each interval bounds offset at its establishment. Propagate the old
        interval by the declared rate before intersection; do not reuse an
        expired proof or change any event's original timestamp. An empty
        intersection is a clock fault, never a reason to select one interval.
        """
        if previous is None:
            return self
        if (type(previous) is not ClockProof or self.clock_epoch != previous.clock_epoch
                or self.drift_ppm != previous.drift_ppm
                or self.established_ns <= previous.established_ns):
            raise ValueError("clock_refinement_identity_rate_or_order")
        if self.established_ns > previous.expires_ns:
            return self
        widening = ((self.established_ns-previous.established_ns)*self.drift_ppm+999999)//1000000
        lower = max(self.offset_lower_ns, previous.offset_lower_ns-widening)
        upper = min(self.offset_upper_ns, previous.offset_upper_ns+widening)
        if lower > upper:
            raise ValueError("clock_refinement_conflict")
        return ClockProof(self.clock_epoch,lower,upper,self.established_ns,self.expires_ns,self.drift_ppm)

    def bounds(self, original_ns: int, now_ns: int):
        """Bounds also cover events before proof establishment and deadlines.

        If offset drift is bounded by r per local nanosecond, an event whose
        initial mapped distance from establishment is D needs at most
        r*(D+w) widening, hence w=ceil(r*D/(1-r)). Using only now-established
        would incorrectly give zero uncertainty to an old event at renewal.
        """
        _integer(original_ns, "original source time")
        _integer(now_ns, "receiver time")
        if not self.established_ns <= now_ns <= self.expires_ns:
            raise ValueError("clock proof unavailable or expired")
        distance = max(now_ns-self.established_ns,
                       abs(original_ns+self.offset_lower_ns-self.established_ns),
                       abs(original_ns+self.offset_upper_ns-self.established_ns))
        denominator = 1000000-self.drift_ppm
        drift = (distance*self.drift_ppm+denominator-1)//denominator
        earliest = original_ns+self.offset_lower_ns-drift
        latest = original_ns+self.offset_upper_ns+drift
        return earliest, latest

    def map(self, original_ns: int, now_ns: int):
        from .domain import SourceTime
        earliest, latest = self.bounds(original_ns, now_ns)
        if earliest < 0 or latest > now_ns:
            raise ValueError("future or unmappable source time")
        return SourceTime(self.clock_epoch, earliest, latest, self.expires_ns, original_ns)


def to_domain_intent(value: WireIntent, proof: ClockProof, now_ns: int, *,
                     expected_robot_id: str, authenticated_participant: str):
    """Translate only after transport identity and clock epoch match."""
    from .domain import FrameReference, GenerationStamp, Intent, PresentedFrame
    from .mapping import Pose
    if value.robot_id != expected_robot_id or value.participant_id != authenticated_participant:
        raise ValueError("transport identity mismatch")
    if value.clock_epoch != proof.clock_epoch:
        raise ValueError("source clock epoch mismatch")
    source = proof.map(value.source_time_ns, now_ns)
    presented = proof.map(value.presented_ns, now_ns)
    # A future authorization endpoint is a deadline, not a sampled event.
    until = min(proof.bounds(value.presentation_valid_until_ns, now_ns)[0], proof.expires_ns)
    stamp = GenerationStamp(value.session_epoch, value.grab_generation, value.stop_generation,
                            value.config_hash, value.model_hash, value.scene_revision, value.calibration_revision)
    return Intent(value.channel, authenticated_participant, stamp, value.sequence, source,
                  Pose(value.position, value.orientation),
                  PresentedFrame(FrameReference(value.frame_epoch, value.frame_id, value.profile_hash),
                                 presented.earliest_ns, until), robot_id=value.robot_id)


def decode_intent(raw: bytes) -> WireIntent:
    """Parse untrusted bytes. No age, authorization or clock evidence is minted."""
    if not isinstance(raw, bytes) or not 1 <= len(raw) <= MAX_PACKET_BYTES:
        raise ValueError("packet size")
    try:
        obj = json.loads(raw, object_pairs_hook=_unique_object,
                         parse_constant=lambda value: (_ for _ in ()).throw(ValueError(value)))
    except (UnicodeError, json.JSONDecodeError, RecursionError) as exc:
        raise ValueError("invalid JSON") from exc
    if type(obj) is not dict or type(obj.get('version')) is not int or obj['version'] not in (1,2):
        raise ValueError('unsupported protocol')
    bound=obj['version']==2
    _exact(obj, _INTENT_KEYS | ({'state_binding'}if bound else set()), "intent")
    if obj["kind"] != "intent":
        raise ValueError("unsupported protocol")
    binding=None
    if bound:
        if type(obj['state_binding'])is not list or len(obj['state_binding'])!=3:
            raise ValueError('physical state binding')
        binding=tuple(_integer(v,'physical edge generation')for v in obj['state_binding'])
    if obj["channel"] not in ("left", "right"):
        raise ValueError("unsupported channel")
    fields = {key: _identity(obj[key], key) for key in _IDENTITY_FIELDS}
    fields.update({key: _integer(obj[key], key) for key in _COUNTER_FIELDS})
    goal = _exact(obj["goal"], {"position", "orientation"}, "goal")
    position, orientation = _vector(goal["position"], 3, "position"), _vector(goal["orientation"], 4, "orientation")
    if abs(sum(x*x for x in orientation)-1.0) > 1e-6:
        raise ValueError("orientation must be a unit quaternion xyzw")
    shown = _exact(obj["presented_frame"], {"reference", "presented_ns", "valid_until_ns"}, "presentation")
    reference = _exact(shown["reference"], {"epoch", "frame_id", "profile_hash"}, "frame reference")
    presented = _integer(shown["presented_ns"], "presented_ns")
    until = _integer(shown["valid_until_ns"], "valid_until_ns")
    if until < presented:
        raise ValueError("presentation interval")
    return WireIntent(**fields, channel=obj["channel"], position=position, orientation=orientation,
                      frame_epoch=_identity(reference["epoch"], "frame epoch"),
                      frame_id=_integer(reference["frame_id"], "frame_id"),
                      profile_hash=_identity(reference["profile_hash"], "profile_hash"),
                      presented_ns=presented, presentation_valid_until_ns=until,state_binding=binding)


def encode_intent(value: WireIntent) -> bytes:
    fields = {key: getattr(value, key) for key in (*_IDENTITY_FIELDS, *_COUNTER_FIELDS)}
    fields.update(version=1, kind="intent", channel=value.channel,
                  goal={"position": value.position, "orientation": value.orientation},
                  presented_frame={"reference": {"epoch": value.frame_epoch, "frame_id": value.frame_id,
                                                  "profile_hash": value.profile_hash},
                                   "presented_ns": value.presented_ns,
                                   "valid_until_ns": value.presentation_valid_until_ns})
    if value.state_binding is not None:
        if type(value.state_binding)is not tuple:raise ValueError('physical state binding')
        fields.update(version=2,state_binding=value.state_binding)
    raw = json.dumps(fields, separators=(",", ":"), allow_nan=False).encode()
    decode_intent(raw)
    return raw


class CallbackGeneration:
    """Retiring a room/stream invalidates callbacks before native cleanup."""
    def __init__(self) -> None:
        self.generation = 0
        self.active = False

    def acquire(self) -> int:
        self.generation += 1
        self.active = True
        return self.generation

    def retire(self) -> None:
        self.active = False
        self.generation += 1

    def current(self, generation: int) -> bool:
        return self.active and self.generation == generation


class NativeProcessOwner:
    """Process-final native disposal, only in a dedicated transport child.

    Construct before any LiveKit object. Close all rooms/sources first, then
    call close while Python can still service callbacks. The installed SDK's
    atexit hook later repeats native disposal; qualification checks this exact
    path. This is never usable in a process sharing FFI ownership elsewhere.
    """
    def __init__(self) -> None:
        from livekit.rtc import _ffi_client as ffi
        if ffi.FfiClient._instance is not None:
            raise RuntimeError("native client already initialized; sole process ownership unavailable")
        # Native background log forwarding can enter a Python callback during
        # interpreter finalization even after native dispose returns. Keep
        # logs on the native stderr sink from first initialization instead.
        # The original callback still handles room/data/media events. This
        # process-local loader adapter never changes installed SDK source.
        os.environ.setdefault("RUST_LOG", "warn")
        original_loader = ffi.get_ffi_lib

        class StderrInitializer:
            def __init__(self, original):
                self.original = original

            @property
            def argtypes(self):
                return self.original.argtypes

            @argtypes.setter
            def argtypes(self, value):
                self.original.argtypes = value

            def __call__(self, callback, capture_logs, sdk, version):
                return self.original(callback, False, sdk, version)

        class StderrLibrary:
            def __init__(self, library):
                self.library = library
                self.livekit_ffi_initialize = StderrInitializer(library.livekit_ffi_initialize)

            def __getattr__(self, name):
                return getattr(self.library, name)

        ffi.get_ffi_lib = lambda: StderrLibrary(original_loader())
        try:
            self.client = ffi.FfiClient.instance
        finally:
            ffi.get_ffi_lib = original_loader
        self.pid = os.getpid()
        self.closed = False
        self.native_log_sink = "rust-stderr"

    def close(self, owners: list["LiveKitOwner"]) -> None:
        if self.closed:
            return
        if os.getpid() != self.pid:
            raise RuntimeError("native owner cannot cross fork")
        if any(not owner.closed or "owned_handles_released" not in owner.phases for owner in owners):
            raise RuntimeError("close every room owner before native process disposal")
        self.client._ffi_lib.livekit_ffi_dispose()
        self.closed = True


class LiveKitOwner:
    """Own one room and its streams/sources, with bounded explicit teardown.

    LiveKit 1.1.20 has no public Room/Track/Participant close API. Their native
    handles must be released before FfiClient's atexit disposal. The narrowly
    scoped private-handle adapter here is version-pinned and regression-tested;
    it never disposes the process-global client or handles of another room.
    """
    def __init__(self, room: Any, timeout_s: float = 3.0) -> None:
        self.room = room
        self.timeout_s = timeout_s
        self.callbacks = CallbackGeneration()
        self.callbacks.acquire()
        self.streams: list[Any] = []
        self.sources: list[Any] = []
        self.tasks: list[asyncio.Task] = []
        self.objects: list[Any] = []
        self.closed = False
        self.phases: list[str] = []

    def retain(self, *objects: Any) -> None:
        self.objects.extend(x for x in objects if x is not None)

    def _snapshot_handles(self) -> None:
        self.retain(self.room)
        participant = getattr(self.room, "_local_participant", None)
        participants = [participant, *getattr(self.room, "remote_participants", {}).values()]
        for part in participants:
            if part is None:
                continue
            self.retain(part)
            for publication in part.track_publications.values():
                self.retain(publication, publication.track)

    def retire_callbacks(self) -> None:
        if "callbacks_retired" not in self.phases:
            self.callbacks.retire()
            self.phases.append("callbacks_retired")

    async def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        self.retire_callbacks()
        errors = []

        async def bounded(label: str, operation: Any) -> None:
            try:
                task = asyncio.ensure_future(operation)
                done, _ = await asyncio.wait({task}, timeout=self.timeout_s)
                if not done:
                    task.cancel()
                    raise TimeoutError(label)
                await task
                self.phases.append(label)
            except Exception as exc:
                errors.append((label, type(exc).__name__))

        for task in self.tasks:
            task.cancel()
        if self.tasks:
            await bounded("tasks_stopped", asyncio.gather(*self.tasks, return_exceptions=True))
        self._snapshot_handles()
        for stream in self.streams:
            await bounded("stream_closed", stream.aclose())
        # Retire the whole owned room. Per-track unpublish is redundant here
        # and SDK 1.1.20's error path can strand a BroadcastQueue.join waiter
        # after removing its unfinished subscriber. Disconnect first also
        # keeps published sources alive until the room has quiesced.
        await bounded("room_disconnected", self.room.disconnect())
        if "room_disconnected" in self.phases:
            for source in self.sources:
                await bounded("source_closed", source.aclose())
        self._snapshot_handles()
        # Disconnect completes native callbacks before owned handle release.
        # If bounded disconnect failed, the child supervisor must terminate
        # this process. Do not dispose handles still used by native callbacks.
        if not errors:
            seen = set()
            for obj in reversed(self.objects):
                handle = getattr(obj, "_ffi_handle", None)
                if handle is not None and id(handle) not in seen:
                    seen.add(id(handle))
                    handle.dispose()
            self.phases.append("owned_handles_released")
        if errors:
            raise RuntimeError(f"bounded teardown incomplete: {errors}")


async def close_room_owners(owners: list[LiveKitOwner]) -> None:
    """Fence every room first, attempt every close, propagate any failure.

    This never disposes the process-global FFI client. Its owner may do so
    only after every room reports successful owned-handle release.
    """
    for owner in owners:
        owner.retire_callbacks()
    errors = []
    for owner in reversed(owners):
        try:
            await owner.close()
        except Exception as exc:
            errors.append(exc)
    if errors:
        raise ExceptionGroup("room owner teardown incomplete", errors)
