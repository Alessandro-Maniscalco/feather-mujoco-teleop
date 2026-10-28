"""Actual model calibration/strict SDK gate and finite independent wheel stops."""
import time
import numpy as np
import pytest
from teleop_v2.body_drive import BaseKinematics,WheelPlanner
from teleop_v2.base_kinematics import normalize_drive_speeds,wheel_command
from teleop_v2.body_dynamics import DynamicsLimits
from teleop_v2.motion import JointState
from teleop_v2.model import PROJECT
from test_body_groups import rig,inputs


@pytest.mark.parametrize('forward,yaw',[(.2,0.),(-.2,0.),(0.,.4),(0.,-.4),(.2,.4),(-.2,-.4)])
def test_base_robot_relative_signed_kinematics_and_strict_alignment(rig,forward,yaw):
    _,plant,p,_,_,_=rig
    limits=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-rounded-interval-prospective.json').wheels
    base=BaseKinematics(plant.model,p,limits);first=base.request(forward,yaw,[0.,0.,0.])
    if not first.aligned:assert first.drive_velocity==(0.,0.,0.)
    aligned=base.request(forward,yaw,first.steering)
    assert aligned.aligned
    for module,angle,speed in zip(base.modules,aligned.steering,aligned.drive_velocity):
        expected=np.array([forward-yaw*module.y_m,yaw*module.x_m])
        actual=np.array([np.cos(angle),np.sin(angle)])*speed*module.radius_m
        assert np.allclose(actual,expected,atol=1e-12,rtol=0)
    stopped=base.request(0.,0.,np.array(first.steering)+.001)
    assert stopped.steering==aligned.steering and stopped.drive_velocity==(0.,0.,0.)


def test_twist_reversal_uses_equivalent_heading_and_reverses_drive(rig):
    _,plant,p,_,_,_=rig;limits=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-rounded-interval-prospective.json').wheels
    base=BaseKinematics(plant.model,p,limits);goal=base.request(0.,.4,[0.]*3)
    forward=base.request(0.,.4,goal.steering);reverse=base.request(0.,-.4,goal.steering)
    assert reverse.steering==pytest.approx(forward.steering)
    assert reverse.drive_velocity==pytest.approx(-np.array(forward.drive_velocity))


@pytest.mark.parametrize('target',[[5.5,0.,-5.5],[3.333]*3,[-3.333]*3,[0.]*3])
def test_finite_wheel_ordinary_and_every_interrupt_have_bounded_stop(target):
    limits=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-rounded-interval-prospective.json').wheels
    planner=WheelPlanner(limits);initial=JointState.create([123.,-47.,28.])
    result=planner.propose(initial,target,.17,deadline_ns=time.monotonic_ns()+200_000_000)
    assert result is not None and result.ordinary.duration==pytest.approx(.17)
    assert result.limits_identity==limits.identity
    end=result.scheduled.sample(result.scheduled.duration)
    assert max(abs(end.velocity))<1e-9 and max(abs(end.acceleration))<1e-9
    assert max(result.stopping_time_s)<=limits.max_brake_time_s
    assert max(result.stopping_travel_rad)<=limits.max_brake_travel_rad


def test_expired_or_out_of_range_wheel_proposals_cannot_extend_a_reference():
    limits=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-rounded-interval-prospective.json').wheels
    planner=WheelPlanner(limits);state=JointState.create([0.]*3)
    assert planner.propose(state,[1.]*3,.17,deadline_ns=time.monotonic_ns())is None
    assert planner.propose(state,[5.5001]*3,.17,deadline_ns=time.monotonic_ns()+200_000_000)is None
    assert np.array_equal(state.velocity,[0.]*3)
    with pytest.raises(ValueError):planner.propose(state,[0.]*3,True,deadline_ns=time.monotonic_ns()+200_000_000)


@pytest.mark.parametrize('moving',['wheel_reference','wheel_measured','root_velocity','root_acceleration'])
def test_heading_change_waits_for_reference_and_actual_drive_rest(rig,moving):
    _,plant,p,_,_,_=rig
    limits=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-rounded-interval-prospective.json').wheels
    base=BaseKinematics(plant.model,p,limits)
    body=JointState.create(plant.data.qpos[plant.body_qids]);wheels=JointState.create([0.]*3)
    measured_wheels=JointState.create([0.]*3);rv=np.zeros(6);ra=np.zeros(6)
    if moving=='wheel_reference':wheels.velocity[0]=.1
    elif moving=='wheel_measured':measured_wheels.velocity[0]=.1
    elif moving=='root_velocity':rv[0]=.1
    else:ra[5]=.1
    arguments=dict(body_reference=body,wheel_reference=wheels,measured_body=body,
        measured_wheels=measured_wheels,root_velocity=rv,root_acceleration=ra)
    requested=base.coordinated_request(0.,.4,**arguments)
    assert requested.brake_before_steering and requested.drive_velocity==(0.,0.,0.)
    # A completely fresh request after the finite/actual stop may steer. No
    # command was cached for automatic execution by the gate.
    wheels.velocity[:]=0;measured_wheels.velocity[:]=0;rv[:]=0;ra[:]=0
    ready=base.coordinated_request(0.,.4,**arguments)
    assert not ready.brake_before_steering and ready.drive_velocity==(0.,0.,0.)
    # Verified rest is a transition, not a demand that independent arm motion
    # leave zero root acceleration throughout a slow steering maneuver.
    ra[5]=.1
    progressing=base.coordinated_request(0.,.4,**arguments)
    assert not progressing.brake_before_steering and base.phase=='steering'
    body.position[17:]=ready.steering
    body.velocity[17:]=.01
    assert base.coordinated_request(0.,.4,**arguments).drive_velocity==(0.,0.,0.)
    body.velocity[:]=0
    driving=base.coordinated_request(0.,.4,**arguments)
    assert driving.aligned and max(abs(np.array(driving.drive_velocity)))>0
    base.withdraw();measured_wheels.velocity[:]=.1
    body.position[17:]=0
    assert base.coordinated_request(0.,.4,**arguments).brake_before_steering


def test_equivalent_heading_drive_reversal_does_not_require_steering_motion(rig):
    _,plant,p,_,_,_=rig
    limits=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-rounded-interval-prospective.json').wheels
    base=BaseKinematics(plant.model,p,limits)
    body=JointState.create(np.zeros(20));wheels=JointState.create([0.]*3,[1.]*3)
    arguments=dict(body_reference=body,wheel_reference=wheels,measured_body=body,
        measured_wheels=wheels,root_velocity=[.06,0.,0.,0.,0.,0.],root_acceleration=[0.]*6)
    goal=base.coordinated_request(-.2,0.,**arguments)
    assert not goal.brake_before_steering and max(goal.drive_velocity)<0

def rolling_fixture(rig,policy='rolling_planar_speed_v1'):
 _,plant,p,_,_,_=rig;limits=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-rounded-interval-prospective.json').wheels
 base=BaseKinematics(plant.model,p,limits,stop_policy=policy)
 body=JointState.create(plant.data.qpos[plant.body_qids]);wheels=JointState.create([0.]*3);measured=JointState.create([0.]*3)
 return base,dict(body_reference=body,wheel_reference=wheels,measured_body=body,measured_wheels=measured,root_velocity=np.zeros(6),root_acceleration=np.zeros(6))

def test_rolling_entry_separates_stopped_roll_from_arm_contact_acceleration(rig):
 base,a=rolling_fixture(rig);a['root_velocity'][3]=.005;a['root_acceleration'][3]=.22
 a['measured_wheels'].velocity[:]=.0005;a['measured_wheels'].acceleration[:]=.2
 result=base.coordinated_request(0.,.4,**a)
 assert not result.brake_before_steering and base.phase=='steering'
 assert result.drive_velocity==(0.,0.,0.)
 legacy,b=rolling_fixture(rig,'full_state_rest_v1');b.update(a)
 assert legacy.coordinated_request(0.,.4,**b).brake_before_steering

@pytest.mark.parametrize('moving',['reference_velocity','reference_acceleration','wheel_velocity','root_x','root_y','root_yaw'])
def test_rolling_entry_never_bypasses_rolling_or_planar_motion(rig,moving):
 base,a=rolling_fixture(rig)
 if moving=='reference_velocity':a['wheel_reference'].velocity[0]=1e-8
 elif moving=='reference_acceleration':a['wheel_reference'].acceleration[0]=1e-8
 elif moving=='wheel_velocity':a['measured_wheels'].velocity[0]=.00200001
 else:a['root_velocity'][{'root_x':0,'root_y':1,'root_yaw':5}[moving]]=.00200001
 result=base.coordinated_request(0.,.4,**a)
 assert result.brake_before_steering and base.phase=='stopping'and result.drive_velocity==(0.,0.,0.)

def test_rolling_entry_still_waits_for_steering_alignment_and_rechecks_zero_drive_reference(rig):
 base,a=rolling_fixture(rig);result=base.coordinated_request(0.,.4,**a)
 a['measured_body'].position[17:]=result.steering;a['measured_body'].velocity[17:]=.01
 assert base.coordinated_request(0.,.4,**a).drive_velocity==(0.,0.,0.)
 a['measured_body'].velocity[:]=0
 assert max(abs(np.asarray(base.coordinated_request(0.,.4,**a).drive_velocity)))>0
 base.withdraw();a['measured_body'].position[17:]=0;a['wheel_reference'].velocity[0]=.01
 assert base.coordinated_request(0.,.4,**a).brake_before_steering

@pytest.mark.parametrize('policy',[None,True,'unknown'])
def test_steering_entry_policy_is_explicit(rig,policy):
    with pytest.raises(ValueError,match='steering_entry'):rolling_fixture(rig,policy)

def test_rhoda_live_swerve_projects_drive_during_heading_changes(rig):
    _,plant,p,_,_,_=rig
    limits=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-rounded-interval-prospective.json').wheels
    base=BaseKinematics(plant.model,p,limits,stop_policy='rhoda_live_v1')
    body=JointState.create(plant.data.qpos[plant.body_qids]);wheels=JointState.create([0.]*3,[.2,-.1,.15])
    measured=JointState.create(plant.data.qpos[plant.wheel_qids],wheels.velocity,wheels.acceleration)
    arguments=dict(body_reference=body,wheel_reference=wheels,measured_body=body,
        measured_wheels=measured,root_velocity=[.04,0.,0.,0.,0.,.01],root_acceleration=[0.]*6)
    forward,yaw=.2,.35
    result=base.coordinated_request(forward,yaw,**arguments)
    assert not result.brake_before_steering and base.phase=='drive'
    assert not result.aligned and max(abs(v)for v in result.drive_velocity)>0
    raw=normalize_drive_speeds([wheel_command(forward,0.,yaw,module,float(q),
        previous_steering_rad=float(q),hysteresis_rad=base.hysteresis)
        for module,q in zip(base.modules,body.position[17:])],
        [limits.reference_velocity_rad_s]*3)
    projected=tuple(c.drive_rad_s*max(0.,np.cos((float(q)-c.steering_rad)*module.steering_sign))
        for c,q,module in zip(raw,body.position[17:],base.modules))
    assert result.drive_velocity==pytest.approx(projected)
    assert max(abs(v)for v in result.drive_velocity)<=limits.reference_velocity_rad_s
    # A new forward/turn mixture is applied while the previous wheel twist is
    # still moving; this is the active non-strict SDK behavior.
    changed=base.coordinated_request(.16,.3,**arguments)
    assert not changed.brake_before_steering and base.phase=='drive'
    assert max(abs(v)for v in changed.drive_velocity)>0
