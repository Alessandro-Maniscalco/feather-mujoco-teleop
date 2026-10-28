"""Exact capture registry, independent optional sender, and stereo projection.

Synthetic captures/decoded frames do not certify headset presentation. The
domain's presented-frame declaration remains a separate instrumented endpoint.
"""
from __future__ import annotations

import asyncio
import math
import struct
from collections import OrderedDict
from dataclasses import dataclass
from typing import Any, Awaitable, Callable


@dataclass(frozen=True)
class EyeGeometry:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    def __post_init__(self) -> None:
        if type(self.width) is not int or type(self.height) is not int or not 0 < self.width <= 4096 or not 0 < self.height <= 4096:
            raise ValueError("invalid raster")
        if not all(math.isfinite(v) for v in (self.fx, self.fy, self.cx, self.cy)) or min(self.fx, self.fy) <= 0:
            raise ValueError("invalid intrinsics")

    def project(self, point: tuple[float, float, float]) -> tuple[float, float]:
        x, y, z = point
        if not all(math.isfinite(v) for v in point) or z <= 0:
            raise ValueError("point must be finite and in front of optical camera")
        return self.fx*x/z+self.cx, self.fy*y/z+self.cy

    def crop_resize(self, x: int, y: int, width: int, height: int, out_width: int, out_height: int) -> "EyeGeometry":
        if min(x, y) < 0 or min(width, height) <= 0 or x+width > self.width or y+height > self.height:
            raise ValueError("crop outside raster")
        return EyeGeometry(out_width, out_height, self.fx*out_width/width, self.fy*out_height/height,
                           (self.cx-x)*out_width/width, (self.cy-y)*out_height/height)


@dataclass(frozen=True)
class Capture:
    reference: Any
    source: Any
    model_hash: str
    mount_hash: str
    left: EyeGeometry
    right: EyeGeometry
    # Row-major homogeneous optical-camera-to-world transforms at capture.
    left_world: tuple[float, ...]
    right_world: tuple[float, ...]
    # Named measured wrist positions and row-major rotations in world at capture.
    wrists_world: tuple[tuple[str, tuple[float, ...], tuple[float, ...]], ...] = ()
    # Optional measured base-to-world pose from this exact capture acquisition.
    # A desired pose remains a distinct annotation, never a measured wrist.
    base_world: tuple[float, ...] | None = None

    def __post_init__(self) -> None:
        if not self.model_hash or not self.mount_hash:
            raise ValueError("capture identity missing")
        if self.base_world is not None and type(self.base_world) is not tuple:
            raise ValueError('immutable measured capture base pose required')
        for matrix in (self.left_world, self.right_world, *((self.base_world,) if self.base_world is not None else ())):
            if len(matrix) != 16 or not all(math.isfinite(x) for x in matrix) or matrix[12:] != (0, 0, 0, 1):
                raise ValueError("invalid capture pose")
            rows = [matrix[i:i+3] for i in (0, 4, 8)]
            for i in range(3):
                for j in range(3):
                    if abs(sum(a*b for a, b in zip(rows[i], rows[j]))-(1 if i == j else 0)) > 1e-6:
                        raise ValueError("capture rotation not orthonormal")
            a, b, c = rows
            det = a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0])
            if abs(det-1) > 1e-6:
                raise ValueError("capture rotation is not proper")
        if self.wrists_world:
            if {row[0] for row in self.wrists_world} != {"left", "right"} or len(self.wrists_world) != 2:
                raise ValueError("both measured capture wrists required")
            for _, position, rotation in self.wrists_world:
                if len(position) != 3 or len(rotation) != 9 or not all(math.isfinite(x) for x in (*position, *rotation)):
                    raise ValueError("invalid capture wrist geometry")


class CaptureRegistry:
    def __init__(self, capacity: int = 120) -> None:
        if type(capacity) is not int or not 1 <= capacity <= 4096:
            raise ValueError("invalid registry capacity")
        self.capacity = capacity
        self._frames: OrderedDict[Any, Capture] = OrderedDict()
        self._epoch = None
        self._used_epochs: set[str] = set()
        self._last_id = -1
        self._last_time = -1

    def begin_epoch(self, epoch: str) -> None:
        if not isinstance(epoch, str) or not 1 <= len(epoch) <= 128 or epoch in self._used_epochs:
            raise ValueError("new capture epoch required")
        if len(self._used_epochs) >= 1024:
            raise ValueError("capture epoch capacity exhausted; restart disarmed")
        self._used_epochs.add(epoch)
        self._epoch = epoch
        self._frames.clear()
        self._last_id = self._last_time = -1

    def register(self, capture: Capture) -> None:
        ref, source = capture.reference, capture.source
        if (ref.epoch != self._epoch or type(ref.frame_id) is not int or ref.frame_id < 0
                or ref.frame_id <= self._last_id or not isinstance(ref.profile_hash, str)
                or not 1 <= len(ref.profile_hash) <= 128):
            raise ValueError("retired or nonadvancing capture identity")
        original = getattr(source, "original", source.earliest_ns)
        if original <= self._last_time or source.latest_ns < source.earliest_ns:
            raise ValueError("nonadvancing capture time")
        self._last_id, self._last_time = ref.frame_id, original
        self._frames[ref] = capture
        while len(self._frames) > self.capacity:
            self._frames.popitem(last=False)

    def resolve(self, reference: Any) -> Any | None:
        capture = self._frames.get(reference)
        return None if capture is None else capture.source

    def capture(self, reference: Any) -> Capture | None:
        return self._frames.get(reference)

    def __len__(self) -> int:
        return len(self._frames)


class DecodedCaptureGate:
    """A decoded pixel buffer alone never yields an eligible frame reference.

    Native startup/repeat frames may omit metadata. Such frames must not reach
    the presentation adapter. Original capture time is exact nanoseconds in
    the negotiated native metadata user-data field, not decode/receipt time.
    """
    def __init__(self, registry: CaptureRegistry, epoch: str, profile_hash: str):
        self.registry, self.epoch, self.profile_hash = registry, epoch, profile_hash

    def resolve(self, frame_id: int | None, original_ns_bytes: bytes | None) -> Capture | None:
        from .domain import FrameReference
        if type(frame_id) is not int or frame_id < 0 or not isinstance(original_ns_bytes, bytes) or len(original_ns_bytes) != 8:
            return None
        capture = self.registry.capture(FrameReference(self.epoch, frame_id, self.profile_hash))
        if capture is None or struct.unpack(">Q", original_ns_bytes)[0] != capture.source.original:
            return None
        return capture


class CaptureStreamRegistry:
    """Trusted producer epochs over one unchanged native video track.

    IDs and original capture times advance across epochs, so delayed native
    metadata cannot accidentally name a replacement capture. A new epoch
    retires all prior records immediately. Model/mount/profile/intrinsics and
    source clock changes require a fresh route.
    """
    def __init__(self, capacity=120):
        self.registry = CaptureRegistry(capacity)
        self.gate = None
        self._epoch = None
        self._identity = None
        self._last_id = self._last_ns = -1

    def register(self, capture):
        ref, source = capture.reference, capture.source
        identity = (capture.model_hash, capture.mount_hash, ref.profile_hash,
                    capture.left, capture.right, source.clock_epoch)
        if self._identity is not None and identity != self._identity:
            raise ValueError("model_mount_profile_clock_changed_requires_new_route")
        if (type(ref.frame_id) is not int or ref.frame_id <= self._last_id or
                not isinstance(ref.profile_hash, str) or not 1 <= len(ref.profile_hash) <= 128 or
                source.original <= self._last_ns or source.latest_ns < source.earliest_ns):
            raise ValueError("nonadvancing_capture_stream")
        if ref.epoch != self._epoch:
            self.registry.begin_epoch(ref.epoch)
            self.gate = DecodedCaptureGate(self.registry, ref.epoch, ref.profile_hash)
            self._epoch = ref.epoch
        self.registry.register(capture)
        self._identity = identity
        self._last_id, self._last_ns = ref.frame_id, source.original

    def resolve(self, frame_id, original_ns_bytes):
        return None if self.gate is None else self.gate.resolve(frame_id, original_ns_bytes)

class LatestOptionalSender:
    """One in-flight and one latest pending item; pixels never await this."""
    def __init__(self, send: Callable[[Any], Awaitable[None]], timeout_s: float = .5) -> None:
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("finite positive timeout required")
        self.send, self.timeout_s = send, timeout_s
        self.queue: asyncio.Queue[Any] = asyncio.Queue(maxsize=1)
        self.superseded = self.failed = self.sent = 0
        self._task: asyncio.Task | None = None
        self.closed = False

    def offer(self, value: Any) -> None:
        if self.closed:
            raise RuntimeError("sender closed")
        if self.queue.full():
            self.queue.get_nowait()
            self.superseded += 1
        self.queue.put_nowait(value)

    def start(self) -> None:
        if self._task is not None or self.closed:
            raise RuntimeError("sender already started or closed")
        self._task = asyncio.create_task(self._run())

    async def _run(self) -> None:
        while not self.closed:
            value = await self.queue.get()
            try:
                await asyncio.wait_for(self.send(value), self.timeout_s)
                self.sent += 1
            except (TimeoutError, OSError):
                self.failed += 1

    async def close(self, timeout_s: float = .1) -> None:
        if self.closed:
            return
        self.closed = True
        if self._task is not None:
            self._task.cancel()
            done, _ = await asyncio.wait({self._task}, timeout=timeout_s)
            if not done:
                raise RuntimeError("optional sender ignored cancellation; terminate owned media child")
            if not self._task.cancelled():
                self._task.exception()
        while not self.queue.empty():
            self.queue.get_nowait()
