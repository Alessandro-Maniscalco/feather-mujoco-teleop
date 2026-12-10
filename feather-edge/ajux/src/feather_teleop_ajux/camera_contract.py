"""Offline camera receipt contract. No device, SDK, network or motion I/O.

This checks declared evidence, not physical calibration or exposure accuracy.
Pose brackets are retained for a separately qualified interpolation/FK adapter.
"""
from dataclasses import dataclass
import math
from typing import Optional


def finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('Expected a finite numeric value')
    return float(value)


def identity(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError('Missing identity')
    return value


@dataclass(frozen=True)
class TimeInterval:
    lower: float
    upper: float

    def __post_init__(self):
        lower, upper = finite(self.lower), finite(self.upper)
        if lower > upper:
            raise ValueError('Reversed time interval')
        object.__setattr__(self, 'lower', lower)
        object.__setattr__(self, 'upper', upper)


@dataclass(frozen=True)
class ClockMap:
    source_domain: str
    source_epoch: str
    offset_s: float
    uncertainty_s: float
    valid_robot_time: TimeInterval

    def __post_init__(self):
        identity(self.source_domain); identity(self.source_epoch)
        finite(self.offset_s)
        if finite(self.uncertainty_s) < 0 or not isinstance(self.valid_robot_time, TimeInterval):
            raise ValueError('Invalid clock mapping')

    def capture_interval(self, frame, now):
        if not self.valid_robot_time.lower <= finite(now) <= self.valid_robot_time.upper:
            raise ValueError('Expired clock mapping')
        if (frame.clock_domain, frame.clock_epoch) != (self.source_domain, self.source_epoch):
            raise ValueError('Unmapped camera clock or epoch')
        # Shift converts the source reference to exposure midpoint. Unknown is
        # deliberately not zero: SDK IMAGE semantics differ across versions.
        if not isinstance(frame.exposure_shift_s, TimeInterval):
            raise ValueError('Unknown image reference to exposure mapping')
        source = finite(frame.source_time_s) + self.offset_s
        result = TimeInterval(source + frame.exposure_shift_s.lower - self.uncertainty_s,
                              source + frame.exposure_shift_s.upper + self.uncertainty_s)
        if not self.valid_robot_time.lower <= result.lower <= result.upper <= self.valid_robot_time.upper:
            raise ValueError('Capture lies outside clock qualification window')
        return result


@dataclass(frozen=True)
class PoseObservation:
    observed: TimeInterval
    position_m: tuple
    rotation_xyzw: tuple
    robot_generation: str
    source: str
    parent_frame: str = 'robot_base'
    child_frame: str = 'camera_optical'

    def __post_init__(self):
        if not isinstance(self.observed, TimeInterval):
            raise ValueError('Unmapped pose timestamp')
        identity(self.robot_generation)
        if self.source != 'measured_fk' or (self.parent_frame, self.child_frame) != ('robot_base', 'camera_optical'):
            raise ValueError('Require measured FK optical pose in robot base, not desired head pose')
        p, q = tuple(map(finite, self.position_m)), tuple(map(finite, self.rotation_xyzw))
        if len(p) != 3 or len(q) != 4 or abs(sum(x*x for x in q)-1) > 1e-6:
            raise ValueError('Pose requires metres and normalized XYZW quaternion')
        object.__setattr__(self, 'position_m', p)
        object.__setattr__(self, 'rotation_xyzw', q)


@dataclass(frozen=True)
class CameraFrame:
    generation: str
    frame_id: int
    calibration_sha256: str
    width: int
    height: int
    eye: str
    projection: str
    pixel_format: str
    stride_bytes: int
    pixels: bytes
    clock_domain: str
    clock_epoch: str
    source_time_s: float
    timestamp_meaning: str
    exposure_shift_s: Optional[TimeInterval]

    def __post_init__(self):
        identity(self.generation); identity(self.clock_domain); identity(self.clock_epoch)
        if type(self.frame_id) is not int or not 0 <= self.frame_id < 2**32:
            raise ValueError('Invalid frame identity')
        if any(type(x) is not int or not 0 < x <= 4096 for x in (self.width, self.height)):
            raise ValueError('Invalid raster')
        channels = {'RGB8': 3, 'BGR8': 3, 'RGBA8': 4, 'BGRA8': 4}.get(self.pixel_format)
        if channels is None or type(self.stride_bytes) is not int or self.stride_bytes < self.width*channels:
            raise ValueError('Unsupported pixel layout or row stride')
        if not isinstance(self.pixels, (bytes, bytearray, memoryview)):
            raise ValueError('Require an owned byte buffer')
        # Snapshot even a mutable SDK-backed view; never retain a reused buffer.
        owned = bytes(self.pixels)
        if len(owned) != self.height*self.stride_bytes:
            raise ValueError('Pixel buffer and raster disagree')
        object.__setattr__(self, 'pixels', owned)
        finite(self.source_time_s)


@dataclass(frozen=True)
class CameraProfile:
    source: str
    generation: str
    calibration_sha256: str
    width: int
    height: int
    eye: str
    maximum_image_age_s: float
    maximum_pose_span_s: float
    robot_generation: str

    def __post_init__(self):
        if self.source not in ('synthetic_fixture', 'hardware_observation'):
            raise ValueError('Declare camera source')
        identity(self.generation)
        identity(self.robot_generation)
        if (not isinstance(self.calibration_sha256, str) or len(self.calibration_sha256) != 64
                or any(x not in '0123456789abcdef' for x in self.calibration_sha256)):
            raise ValueError('Missing calibration fingerprint')
        if any(type(x) is not int or not 0 < x <= 4096 for x in (self.width, self.height)):
            raise ValueError('Invalid calibrated raster')
        if self.eye not in ('mono', 'left', 'right'):
            raise ValueError('Side-by-side is not a single calibrated eye')
        if not 0 < finite(self.maximum_image_age_s) <= .5:
            raise ValueError('Image age exceeds existing video bound')
        if not 0 < finite(self.maximum_pose_span_s) <= .25:
            raise ValueError('Pose bracket exceeds existing state bound')


class CameraGate:
    """Admit one atomic image/time/calibration receipt, never authorize motion."""
    def __init__(self, profile):
        self.profile = profile
        self.last_frame = None
        self.last_source_time_s = None
        self.last_clock_identity = None
        self.last_capture_interval = None

    def observe(self, frame, clock, before, after, now):
        profile = self.profile
        now = finite(now)
        if (frame.generation, frame.calibration_sha256, frame.width, frame.height, frame.eye) != (
                profile.generation, profile.calibration_sha256, profile.width, profile.height, profile.eye):
            raise ValueError('Frame identity/calibration/raster mismatch')
        if frame.projection != 'rectified_pinhole':
            raise ValueError('Raw distorted pixels cannot use rectified rays')
        meanings = ('scene_snapshot',) if profile.source == 'synthetic_fixture' else ('sdk_image', 'exposure_midpoint')
        if frame.timestamp_meaning not in meanings:
            raise ValueError('Call/publication time is not a capture timestamp')
        if (frame.timestamp_meaning in ('scene_snapshot', 'exposure_midpoint')
                and frame.exposure_shift_s != TimeInterval(0, 0)):
            raise ValueError('Direct capture reference must have zero shift')
        if self.last_frame is not None and frame.frame_id <= self.last_frame:
            raise ValueError('Reordered or repeated frame')
        if self.last_source_time_s is not None and frame.source_time_s <= self.last_source_time_s:
            raise ValueError('New ID cannot rejuvenate a cached camera measurement')
        clock_identity = (clock.source_domain, clock.source_epoch)
        if self.last_clock_identity is not None and clock_identity != self.last_clock_identity:
            raise ValueError('Clock restart requires a new camera gate')
        captured = clock.capture_interval(frame, now)
        if (self.last_capture_interval is not None and captured.lower+captured.upper
                <= self.last_capture_interval.lower+self.last_capture_interval.upper):
            raise ValueError('Mapped capture reference moved backwards')
        age = TimeInterval(now-captured.upper, now-captured.lower)
        if age.lower < 0 or age.upper > profile.maximum_image_age_s:
            raise ValueError('Stale or future image interval')
        if not isinstance(before, PoseObservation) or not isinstance(after, PoseObservation):
            raise ValueError('Require two measured pose observations')
        if before.robot_generation != profile.robot_generation or after.robot_generation != profile.robot_generation:
            raise ValueError('Pose belongs to a different robot session')
        if not before.observed.upper <= captured.lower <= captured.upper <= after.observed.lower:
            raise ValueError('Measured poses do not bracket the whole capture interval')
        if after.observed.upper > now or after.observed.upper-before.observed.lower > profile.maximum_pose_span_s:
            raise ValueError('Future or excessively wide pose bracket')
        self.last_frame, self.last_source_time_s = frame.frame_id, frame.source_time_s
        self.last_clock_identity, self.last_capture_interval = clock_identity, captured
        return dict(source=profile.source, frame_id=frame.frame_id, generation=frame.generation,
                    calibration_sha256=frame.calibration_sha256, capture_interval=captured,
                    age_interval=age, pose_bracket=(before, after),
                    physical_calibration_verified=False, execution_authorized=False)
