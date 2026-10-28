"""Mixed linear/angular references and independent finite braking."""
from dataclasses import replace
import json
import numpy as np
import pytest
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.model import SimulationProfile,PROJECT,RobotModel
from teleop_v2.body_geometry import BodyGeometry
from teleop_v2.motion import MotionGenerator,JointState,BrakeTrajectory

PATH=PROJECT/'profiles/body-motion-limits-prospective.json'


def test_descriptor_keeps_units_and_per_axis_brake_travel_distinct():
    p=BodyMotionProfile.load(PATH)
    assert p.axes[16].name=='TwC' and p.axes[16].unit=='metres'
    assert p.axes[16].effort_unit=='newtons'
    assert p.max_brake_travel[16]==.01 and p.max_brake_travel[0]==.08
    assert p.max_brake_travel[17]==.5
    assert 'tracking_error_rad' not in p.raw and 'max_brake_travel_rad' not in p.raw
    with pytest.raises(ValueError):p.motion_velocity[16]=100
    # A math descriptor cannot accidentally become an enabled runtime profile.
    with pytest.raises(ValueError):SimulationProfile.load(PATH)


def test_constant_views_cannot_mutate_limits_or_leak_into_a_revised_profile():
    p=BodyMotionProfile.load(PATH);identity=p.identity
    expected=p.reference_acceleration.copy()
    with pytest.raises(ValueError):p.reference_acceleration[0]=100
    with pytest.raises(TypeError):p.raw['physics_period_s']=1.
    revised=replace(p,axes=(replace(p.axes[0],reference_acceleration=p.axes[0].reference_acceleration*.5),*p.axes[1:]))
    assert revised.reference_acceleration[0]==expected[0]*.5
    assert np.array_equal(p.reference_acceleration,expected)and p.identity==identity
    assert revised.identity!=identity


def test_linear_motion_and_brake_obey_linear_bounds_without_angular_aliases():
    p=BodyMotionProfile.load(PATH)
    origin=(p.lower+p.upper)/2
    state=JointState.create(origin)
    target=origin.copy();target[16]+=.05
    trajectory=MotionGenerator(p).propose(state,target)
    assert trajectory is not None
    path=trajectory.export()
    _,_,v,a,j=path.extrema()
    assert v[16]<=.02+1e-12 and a[16]<=.15+1e-12 and j[16]<=3.+1e-12
    assert path.sample(path.duration).position[16]==pytest.approx(target[16],abs=1e-12)
    moving=JointState.create(origin,np.eye(1,20,16)[0]*.02,np.eye(1,20,16)[0]*.15)
    brake=BrakeTrajectory(moving,p)
    assert brake.envelope_travel[16]<=.01 and brake.envelope_time[16]<=.8
    assert max(abs(brake.sample(brake.duration).velocity))<1e-12


@pytest.mark.parametrize('field,value',[('unit','radians'),('effort_unit','newton_metres'),
    ('reserve',0),('velocity',float('nan')),('reference_velocity',.1),('max_brake_travel',-1)])
def test_bad_linear_units_or_motion_limits_reject(tmp_path,field,value):
    raw=json.loads(PATH.read_text());raw['axes'][16][field]=value
    path=tmp_path/'bad.json';path.write_text(json.dumps(raw))
    with pytest.raises(ValueError):BodyMotionProfile.load(path)


def test_torso_candidate_proves_full_body_and_all_independent_brakes():
    p=BodyMotionProfile.load(PATH)
    base=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json')
    model=RobotModel(profile=base);geometry=BodyGeometry(model)
    q=np.array(json.loads((PROJECT.parents[1]/'qualification/evidence/numerics-20261016-equilibrium-diagnostic/equilibrium-initial-condition.json').read_text())['qpos'])
    state=JointState.create(q[geometry.qids]);target=state.position.copy();target[16]+=.05
    proposed=MotionGenerator(p).propose(state,target);assert proposed is not None
    own=proposed.export().slice(0.,.2)
    complete=own.then(BrakeTrajectory(own.sample(own.duration),p).export())
    certificate=geometry.validator(p).validate_scheduled(complete,q)
    assert certificate.accepted,certificate
    assert certificate.proof_kind=='scheduled' and 'twenty-axis' in certificate.backend
    validator=geometry.validator(p)
    assert validator.drift_valid(certificate,q,state.position)
    moved=q.copy();moved[geometry.qids[16]]+=.0004
    assert validator.drift_valid(certificate,moved,state.position)
    moved[geometry.qids[16]]+=.0002
    assert not validator.drift_valid(certificate,moved,state.position)
    moved=q.copy();moved[2]+=.000201
    assert not validator.drift_valid(certificate,moved,state.position)
