"""Prospective normal-speed descriptor: actual analytic emergency brake corners."""
from itertools import product
import numpy as np
import pytest
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.model import PROJECT
from teleop_v2.motion import JointState,BrakeTrajectory

@pytest.mark.parametrize('name,acceleration_limit',[('normal-streaming',6.),('sdk-rate',5.)])
def test_normal_arm_reference_corners_stop_inside_declared_travel_and_measured_limits(name,acceleration_limit):
    p=BodyMotionProfile.load(PROJECT/f'profiles/body-motion-{name}-prospective.json')
    old=BodyMotionProfile.load(PROJECT/'profiles/body-motion-rounded-interval-prospective.json')
    assert p.identity!=old.identity and p.axes[14:]==old.axes[14:]
    for field in ('velocity','acceleration','jerk','effort','tracking_error','lower','upper'):
        assert np.array_equal(p.array(field),old.array(field))
    position=(p.lower+p.upper)/2
    for sign,acceleration in product((-1.,1.),(-acceleration_limit,0.,acceleration_limit)):
        v=np.zeros(20);a=np.zeros(20);v[:14]=sign*.9;a[:14]=acceleration
        brake=BrakeTrajectory(JointState.create(position,v,a),p)
        assert np.all(brake.envelope_time<=p.max_brake_time)
        assert np.all(brake.envelope_travel<=p.max_brake_travel)
        for t in np.r_[np.arange(0,brake.duration,.002),brake.duration]:
            state=brake.sample(float(t))
            assert np.all(abs(state.position-position)<=p.max_brake_travel+1e-12)
            assert np.all(abs(state.velocity)<=p.motion_velocity+1e-12)
            assert np.all(abs(state.acceleration)<=p.array('acceleration')+1e-12)
        end=brake.sample(brake.duration)
        assert max(abs(end.velocity))<1e-12 and max(abs(end.acceleration))<1e-12
