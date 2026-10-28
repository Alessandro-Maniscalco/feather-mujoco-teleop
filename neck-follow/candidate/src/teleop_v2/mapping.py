"""Metre/radian, right-handed grab mapping. No plant or XR ownership.

Independently implemented from the accepted contract, with the old
WristGrabTarget dynamic-attachment semantics used only as a reviewed reference.
Quaternions are xyzw; R_BX maps XR vectors into robot-base vectors.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

import numpy as np


def _vector(values: Iterable[float], size: int) -> tuple[float, ...]:
    result = tuple(float(v) for v in values)
    if len(result) != size or not all(math.isfinite(v) for v in result):
        raise ValueError(f"expected {size} finite values")
    return result


def quaternion_matrix(q: Iterable[float]) -> np.ndarray:
    x, y, z, w = _vector(q, 4)
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if abs(norm - 1.0) > 1e-6:
        raise ValueError("orientation must be a unit xyzw quaternion")
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return np.array(((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
                     (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
                     (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y))))


def matrix_quaternion(matrix: np.ndarray) -> tuple[float, ...]:
    m = np.asarray(matrix, dtype=float)
    if m.shape != (3, 3) or not np.isfinite(m).all():
        raise ValueError("rotation must be finite 3x3")
    if not np.allclose(m.T @ m, np.eye(3), atol=1e-8, rtol=0) or abs(np.linalg.det(m)-1) > 1e-8:
        raise ValueError("rotation must be proper orthonormal")
    # Eigenvector of the symmetric quaternion matrix remains stable at pi.
    k = np.array(((m[0,0]-m[1,1]-m[2,2], m[1,0]+m[0,1], m[2,0]+m[0,2], m[2,1]-m[1,2]),
                  (m[1,0]+m[0,1], m[1,1]-m[0,0]-m[2,2], m[2,1]+m[1,2], m[0,2]-m[2,0]),
                  (m[2,0]+m[0,2], m[2,1]+m[1,2], m[2,2]-m[0,0]-m[1,1], m[1,0]-m[0,1]),
                  (m[2,1]-m[1,2], m[0,2]-m[2,0], m[1,0]-m[0,1], m.trace()))) / 3
    _, vectors = np.linalg.eigh(k)
    q = vectors[:, -1]
    if q[3] < 0:
        q = -q
    return tuple(float(v) for v in q)


@dataclass(frozen=True)
class Pose:
    position: tuple[float, ...]
    orientation: tuple[float, ...]

    def __post_init__(self) -> None:
        object.__setattr__(self, "position", _vector(self.position, 3))
        object.__setattr__(self, "orientation", _vector(self.orientation, 4))
        quaternion_matrix(self.orientation)


@dataclass(frozen=True)
class GrabMapping:
    """Frozen acknowledged measured wrist and dynamic controller attachment."""

    anchor: Pose
    controller_anchor: Pose
    rotation_bx: tuple[tuple[float, ...], ...]
    attachment: tuple[float, ...] = (0.0, 0.0, 0.0)
    translation_gain: float = 2.0

    def __post_init__(self) -> None:
        rotation = np.asarray(self.rotation_bx, dtype=float)
        matrix_quaternion(rotation)  # Reject reflections/scale instead of repairing them.
        object.__setattr__(self, "rotation_bx", tuple(tuple(float(v) for v in row) for row in rotation))
        object.__setattr__(self, "attachment", _vector(self.attachment, 3))
        if not math.isfinite(self.translation_gain) or self.translation_gain <= 0:
            raise ValueError("translation gain must be finite and positive")

    def goal(self, controller: Pose) -> Pose:
        r_bx = np.asarray(self.rotation_bx)
        r_start = quaternion_matrix(self.controller_anchor.orientation)
        r_now = quaternion_matrix(controller.orientation)
        offset = np.asarray(self.attachment)
        point_start = np.asarray(self.controller_anchor.position) + r_start @ offset
        point_now = np.asarray(controller.position) + r_now @ offset
        position = np.asarray(self.anchor.position) + self.translation_gain * r_bx @ (point_now-point_start)
        rotation = r_bx @ (r_now @ r_start.T) @ r_bx.T @ quaternion_matrix(self.anchor.orientation)
        return Pose(tuple(position), matrix_quaternion(rotation))


def angular_error(a: Pose, b: Pose) -> float:
    relative = quaternion_matrix(a.orientation).T @ quaternion_matrix(b.orientation)
    return math.acos(float(np.clip((relative.trace()-1)/2, -1, 1)))
