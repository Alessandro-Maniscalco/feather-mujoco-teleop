"""Bounded immutable single-arm coefficients for owned-process handoff.

This is not a network protocol or a proof. The receiver reconstructs a checked
polynomial and must still check certificate identity, both origins, measured
state, current authority and deadlines. No pickle graph is needed for the path.
"""
from __future__ import annotations

import struct

from .motion import PolynomialPhase, PolynomialTrajectory

MAGIC = b"TPP1"
_HEADER = struct.Struct("!4sd7B")
_PHASE = struct.Struct("!5d")
MAX_BYTES = _HEADER.size + 7*32*_PHASE.size


def encode_polynomial(path: PolynomialTrajectory) -> bytes:
    if (type(path) is not PolynomialTrajectory or type(path.axes) is not tuple or
        len(path.axes) != 7 or any(type(axis) is not tuple or not 0 < len(axis) <= 32 for axis in path.axes)):
        raise ValueError("invalid_polynomial_shape")
    # Exact frozen phase identity excludes arbitrary custom serializers. The
    # receiving constructor independently checks all scalars and continuity.
    if any(type(phase) is not PolynomialPhase for axis in path.axes for phase in axis):
        raise ValueError("invalid_polynomial_phase_type")
    try:
        return _HEADER.pack(MAGIC, path.duration, *(len(axis) for axis in path.axes)) + b"".join(
            _PHASE.pack(phase.duration, phase.position, phase.velocity, phase.acceleration, phase.jerk)
            for axis in path.axes for phase in axis)
    except (struct.error, TypeError, OverflowError) as error:
        raise ValueError("invalid_polynomial_coefficient") from error


def decode_polynomial(encoded: bytes) -> PolynomialTrajectory:
    if type(encoded) is not bytes or not _HEADER.size <= len(encoded) <= MAX_BYTES:
        raise ValueError("invalid_polynomial_bytes")
    magic, duration, *counts = _HEADER.unpack_from(encoded)
    if (magic != MAGIC or any(not 0 < count <= 32 for count in counts) or
        len(encoded) != _HEADER.size + sum(counts)*_PHASE.size):
        raise ValueError("invalid_polynomial_encoding")
    offset, axes = _HEADER.size, []
    for count in counts:
        phases = []
        for _ in range(count):
            phases.append(PolynomialPhase(*_PHASE.unpack_from(encoded, offset)))
            offset += _PHASE.size
        axes.append(tuple(phases))
    # Independent owner validation: finite duration/coefficient values,
    # nonnegative durations, exact shape/count limits and every p/v/a join.
    return PolynomialTrajectory(duration, tuple(axes))
