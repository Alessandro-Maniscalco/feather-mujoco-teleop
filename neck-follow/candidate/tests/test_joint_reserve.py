"""Every joint face includes tracking error and the complete braking envelope.

Geometry is deliberately replaced with an accepting oracle in these tests so
an incidental collision cannot hide a faulty joint-limit acceptance decision.
Actual model geometry is classified separately by run_joint_reserve.py.
"""
from types import SimpleNamespace

import numpy as np
import pytest

from teleop_v2.model import SimulationProfile
from teleop_v2.motion import BrakeTrajectory, PolynomialPhase, PolynomialTrajectory, brake_bounds
from teleop_v2.planner import CollisionValidator


def joint_only_validator(profile):
    validator = CollisionValidator.__new__(CollisionValidator)
    validator.model = SimpleNamespace(profile=profile, identity="joint-envelope-only", mj=SimpleNamespace(nq=14))
    validator.backend = "analytic-joint-only-no-geometry-claim"
    validator.neck_geometry = None
    validator._clearance = lambda *_: (True, 1., 0)
    return validator


def polynomial(position, velocity=None, acceleration=None, duration=.04):
    velocity = np.zeros(14) if velocity is None else velocity
    acceleration = np.zeros(14) if acceleration is None else acceleration
    return PolynomialTrajectory(duration, tuple((PolynomialPhase(duration, float(p), float(v), float(a), 0.),)
        for p, v, a in zip(position, velocity, acceleration)))


@pytest.mark.parametrize("axis", range(14))
@pytest.mark.parametrize("side", ("lower", "upper"))
def test_each_measured_joint_face_rejects_missing_tracking_headroom(axis, side):
    profile = SimulationProfile.load()
    validator = joint_only_validator(profile)
    q = (profile.lower+profile.upper)/2
    inward = 1 if side == "lower" else -1
    edge = getattr(profile, side)[axis]
    q[axis] = edge+inward*profile.raw["tracking_error_rad"]/2
    candidate = validator.validate(polynomial(q), q)
    assert not candidate.accepted and candidate.reason == "joint_or_brake_envelope"
    assert candidate.queries == 0
    q[axis] = edge+inward*(profile.raw["tracking_error_rad"]+1e-8)
    assert validator.validate(polynomial(q), q).accepted
    # The worst allowed measured position still has the full one-degree reserve.
    measured = q[axis]-inward*profile.raw["tracking_error_rad"]
    assert profile.lower[axis] <= measured <= profile.upper[axis]


@pytest.mark.parametrize("axis", range(14))
@pytest.mark.parametrize("side", ("lower", "upper"))
def test_each_joint_face_encloses_all_interruption_brakes_and_tracking(axis, side):
    profile = SimulationProfile.load()
    validator = joint_only_validator(profile)
    outward = -1 if side == "lower" else 1
    for speed, acceleration in ((.005,.02),(.005,-.02),(-.005,.02),(-.005,-.02),(0.,.02),(.00001,-.05)):
        q = (profile.lower+profile.upper)/2
        v, a = np.zeros(14), np.zeros(14)
        v[axis], a[axis] = outward*speed, outward*acceleration
        initial = polynomial(q, v, a)
        low, high, vb, ab, _ = initial.extrema()
        travel = brake_bounds(vb, ab, profile.reference_acceleration, profile.reference_jerk)[1]
        centre = initial.sample(initial.duration/2).position
        radius = np.maximum(centre-low, high-centre)+travel+profile.raw["tracking_error_rad"]
        # Place the conservative envelope 10 nrad inside the selected face.
        envelope = centre[axis]+outward*radius[axis]
        q[axis] += getattr(profile, side)[axis]-outward*1e-8-envelope
        path = polynomial(q, v, a)
        assert validator.validate(path, q).accepted
        for t in np.linspace(0., path.duration, 9):
            braking = BrakeTrajectory(path.sample(float(t)), profile).export()
            brake_low, brake_high, *_ = braking.extrema()
            assert brake_low[axis]-profile.raw["tracking_error_rad"] >= profile.lower[axis]-1e-12
            assert brake_high[axis]+profile.raw["tracking_error_rad"] <= profile.upper[axis]+1e-12
        # Crossing the same envelope boundary by 10 nrad must reject even if
        # collision checks would otherwise accept the candidate.
        q[axis] += outward*2e-8
        rejected = validator.validate(polynomial(q, v, a), q)
        assert not rejected.accepted and rejected.reason == "joint_or_brake_envelope"
