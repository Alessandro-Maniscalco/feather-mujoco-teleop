"""Complete independent-stop bounds, near-limit admission and coupled rejection."""
import copy,json,time
from pathlib import Path
from types import SimpleNamespace
import mujoco
import numpy as np
import pytest
from teleop_v2.brake_enclosure import brake_box,cartesian_enclosure
from teleop_v2.model import RobotModel,SimulationProfile
from teleop_v2.motion import BrakeTrajectory,JointState,MotionGenerator,PolynomialPhase,PolynomialTrajectory
from teleop_v2.planner import CollisionValidator

def profile(policy='absolute_then_signed_cartesian_v2'):
    raw=copy.deepcopy(SimulationProfile.load().raw)
    raw.update(reference_velocity_fraction=1/3,reference_acceleration_fraction=2/3,
        reference_jerk_fraction=1/3,brake_enclosure_policy=policy)
    return SimulationProfile(raw)

@pytest.mark.parametrize('seed',range(12))
def test_signed_state_box_encloses_exact_polynomial_brakes_including_interior_reversal(seed):
    p=profile();rng=np.random.default_rng(20261018+seed);n=14
    v=rng.uniform(-.04,.04,n);a=rng.uniform(-.5,.5,n)
    vl,vh=v-.005,v+.005;al,ah=np.maximum(-.5,a-.04),np.minimum(.5,a+.04)
    if seed%3==0:
        # Narrow interval straddles the cancellation velocity-zero boundary.
        a=np.full(n,(-1 if seed%2 else 1)*.3);v=-np.sign(a)*a*a/(2*p.reference_jerk)
        vl,vh=v-1e-9,v+1e-9;al,ah=a-1e-8,a+1e-8
    lo,hi,duration,velocity=brake_box(vl,vh,al,ah,p.reference_acceleration,p.reference_jerk)
    states=[(v,a) for v in (vl,vh) for a in (al,ah)]
    states += [(rng.uniform(vl,vh),rng.uniform(al,ah)) for _ in range(4)]
    for v,a in states:
        brake=BrakeTrajectory(JointState.create(np.zeros(n),v,a),p)
        actual_lo,actual_hi,actual_v,_,_=brake.export().extrema()
        assert np.all(lo<=actual_lo+2e-12) and np.all(hi>=actual_hi-2e-12)
        assert brake.duration<=max(duration)+2e-12
        assert np.all(actual_v<=velocity+2e-12)

@pytest.mark.parametrize('fault',['shape','empty','nonfinite','reordered_v','reordered_a','acceleration','zero_acceleration','zero_jerk'])
def test_unqualified_state_boxes_refuse_without_allocating_unbounded_work(fault):
    arrays=[np.zeros(14),np.ones(14)*.01,np.zeros(14),np.ones(14)*.1,np.ones(14)*.5,np.ones(14)*2]
    if fault=='shape':arrays[0]=np.zeros((2,7))
    elif fault=='empty':arrays=[np.array([]) for _ in arrays]
    elif fault=='nonfinite':arrays[0][0]=np.nan
    elif fault=='reordered_v':arrays[0][0]=1
    elif fault=='reordered_a':arrays[2][0]=1
    elif fault=='acceleration':arrays[3][0]=1
    elif fault=='zero_acceleration':arrays[4][0]=0
    else:arrays[5][0]=0
    with pytest.raises(ValueError):brake_box(*arrays)


def test_twenty_mixed_unit_axes_enclose_actual_independent_brakes():
    from teleop_v2.body_limits import BodyMotionProfile
    from teleop_v2.model import PROJECT
    p=BodyMotionProfile.load(PROJECT/'profiles/body-motion-limits-prospective.json')
    rng=np.random.default_rng(202610191931)
    for _ in range(16):
        v=rng.uniform(-.3,.3,20)*p.reference_velocity
        a=rng.uniform(-.3,.3,20)*p.reference_acceleration
        dv=.03*p.reference_velocity;da=.03*p.reference_acceleration
        low,high,dt,peak=brake_box(v-dv,v+dv,a-da,a+da,p.reference_acceleration,p.reference_jerk)
        for vi,ai in [(v-dv,a-da),(v+dv,a+da),(v-dv,a+da),(v+dv,a-da),
                      (rng.uniform(v-dv,v+dv),rng.uniform(a-da,a+da))]:
            brake=BrakeTrajectory(JointState.create(np.zeros(20),vi,ai),p)
            qlo,qhi,vm,_,_=brake.export().extrema()
            assert np.all(low<=qlo+2e-12)and np.all(high>=qhi-2e-12)
            assert np.all(brake.durations<=dt+2e-12)and np.all(vm<=peak+2e-12)
    with pytest.raises(ValueError):brake_box(*[np.zeros(21)]*4,*[np.ones(21)]*2)


def test_signed_polynomial_extrema_include_interior_reversal_and_phase_boundaries():
    # v(t)=.02-.3t+.5t² has an interior minimum at.3s. It changes
    # sign inside the phase; acceleration crosses zero there too.
    first=PolynomialPhase(.5,.4,.02,-.3,1.)
    q,v,a=first.sample(.5)
    second=PolynomialPhase(.2,q,v,a,-2.)
    path=PolynomialTrajectory(.7,((first,second),))
    for lo,hi in ((0.,.7),(.1,.6),(.25,.35),(.5,.7),(.3,.3)):
        ql,qh,vl,vh,al,ah,j=path.extrema(lo,hi,signed=True)
        ordinary=path.extrema(lo,hi)
        assert np.array_equal(ordinary[0],ql)and np.array_equal(ordinary[1],qh)
        assert np.array_equal(ordinary[2],np.maximum(abs(vl),abs(vh)))
        assert np.array_equal(ordinary[3],np.maximum(abs(al),abs(ah)))
        for t in np.linspace(lo,hi,121):
            s=path.sample(float(t))
            assert np.all(ql-1e-14<=s.position)and np.all(s.position<=qh+1e-14)
            assert np.all(vl-1e-14<=s.velocity)and np.all(s.velocity<=vh+1e-14)
            assert np.all(al-1e-14<=s.acceleration)and np.all(s.acceleration<=ah+1e-14)
    assert path.extrema(0.,.5,signed=True)[2][0]==pytest.approx(-.025)

@pytest.fixture(scope='module')
def models():
    return RobotModel(profile=profile('absolute_cartesian_v1')),RobotModel(profile=profile())

def initial_qpos():
    path=Path(__file__).resolve().parents[1]/'qualification/evidence/numerics-20261016-equilibrium-diagnostic/equilibrium-initial-condition.json'
    return np.array(json.loads(path.read_text())['qpos'])

def near_face_forecast(model):
    p=model.profile;q=initial_qpos();target=q[model.qpos_ids].copy()
    target[0]=p.lower[0]+.006;start=target.copy();start[0]+=.03;q[model.qpos_ids]=start
    path=MotionGenerator(p).propose(JointState.create(start),target).export()
    h=p.raw['max_pursuit_s'];forecast=path.slice(0,h).then(BrakeTrajectory(path.sample(h),p).export())
    return q,forecast

def test_actual200ms_near_face_forecast_retains_reserve_with_tighter_complete_proof(models):
    old,new=models;q,path=near_face_forecast(new)
    before=CollisionValidator(old).validate_scheduled(path,q)
    after=CollisionValidator(new).validate_scheduled(path,q)
    assert not before.accepted and before.reason=='joint_or_brake_envelope'
    assert after.accepted and after.backend.endswith('/signed-interval-cartesian-v2')
    assert after.horizon_s==path.duration and after.minimum_margin_m>=0
    # Every initial ordinary state and complete exact brake remains in the
    # same final Cartesian product, not only a matching-time geometry box.
    lo,hi,_,_,_=cartesian_enclosure(path,path.duration,new.profile)
    for t in np.linspace(0,path.duration,41):
        brake=BrakeTrajectory(path.sample(float(t)),new.profile).export()
        actual_lo,actual_hi,_,_,_=brake.extrema()
        assert np.all(actual_lo>=lo-2e-12) and np.all(actual_hi<=hi+2e-12)

def test_expired_refinement_and_interval_budget_are_explicit_rejections(models):
    _,model=models;q,path=near_face_forecast(model)
    with pytest.raises(TimeoutError,match='validation_deadline'):
        cartesian_enclosure(path,path.duration,model.profile,deadline_ns=time.monotonic_ns()-1)
    with pytest.raises(ValueError,match='interval_budget'):
        cartesian_enclosure(path,path.duration,model.profile,interval_s=1e-9)
    certificate=CollisionValidator(model).validate_scheduled(path,q,deadline_ns=time.monotonic_ns()-1)
    assert not certificate.accepted and certificate.reason=='validation_deadline' and certificate.queries==0

def test_batch_finishing_after_original_deadline_never_returns_enclosure(monkeypatch):
    import teleop_v2.brake_enclosure as enclosure
    p=profile()
    path=PolynomialTrajectory(.04,tuple((PolynomialPhase(.04,0.,.01,0.,0.),)for _ in range(14)))
    clock=[10]
    original=enclosure._brake_arrays
    def delayed(arrays):
        result=original(arrays);clock[0]=101
        return result
    monkeypatch.setattr(enclosure,'_brake_arrays',delayed)
    monkeypatch.setattr(enclosure.time,'monotonic_ns',lambda:clock[0])
    with pytest.raises(TimeoutError,match='validation_deadline'):
        enclosure.cartesian_enclosure(path,.04,p,deadline_ns=100)

def test_already_certified_cartesian_path_keeps_cheap_first_proof(models,monkeypatch):
    import teleop_v2.brake_enclosure as enclosure
    _,model=models;q=initial_qpos();positions=q[model.qpos_ids]
    path=PolynomialTrajectory(.2,tuple((PolynomialPhase(.2,float(x),0.,0.,0.),) for x in positions))
    def forbidden(*a,**kw):raise AssertionError('An accepted full Cartesian proof needed refinement')
    monkeypatch.setattr(enclosure,'cartesian_enclosure',forbidden)
    certificate=CollisionValidator(model).validate_scheduled(path,q)
    assert certificate.accepted and '/signed-' not in certificate.backend

@pytest.mark.parametrize('native',[False,True])
def test_swept_interior_obstacle_remains_rejected_with_refinement(native):
    from test_plant import adversarial_model
    model=adversarial_model();model.profile.raw['brake_enclosure_policy']='absolute_then_signed_cartesian_v2'
    q=np.zeros(14);q[0],q[3],q[10]=-.03,-1.,1.
    target=q.copy();target[0]=.03
    path=MotionGenerator(model.profile).propose(JointState.create(q),target).export()
    validator=CollisionValidator(model,native=native)
    assert validator.static_clearance(q)[0] and validator.static_clearance(target)[0]
    certificate=validator.validate(path,q,horizon_s=path.duration)
    assert not certificate.accepted and certificate.reason=='collision_enclosure'

def independently_stopping_model():
    p=profile();p.raw['tracking_error_rad']=1e-5
    bodies=[]
    for i in range(14):
        location='0 0 0' if i in (0,7) else f'{3*i} 3 0'
        geometry='1 0 0' if i in (0,7) else '0 0 0'
        bodies.append(f'<body name="b{i}" pos="{location}"><joint name="j{i}" axis="0 0 1"/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/><geom type="sphere" pos="{geometry}" size=".005"/></body>')
    m=mujoco.MjModel.from_xml_string('<mujoco><worldbody>'+''.join(bodies)+'</worldbody></mujoco>')
    ids=np.array([m.joint(f'j{i}').id for i in range(14)])
    return SimpleNamespace(mj=m,profile=p,arm_jids=ids,qpos_ids=m.jnt_qposadr[ids],dof_ids=m.jnt_dofadr[ids],identity='independent-stops-synthetic-v1')

@pytest.mark.parametrize('native',[False,True])
def test_early_stopped_arm_and_later_continuing_arm_cannot_escape_global_product(native):
    model=independently_stopping_model();p=model.profile;q=np.zeros(14);q[0]=.0145;q[3],q[10]=-1.,1.
    velocity=np.zeros(14);velocity[[0,7]]=.005
    ordinary=PolynomialTrajectory(.2,tuple((PolynomialPhase(.2,float(x),float(v),0.,0.),) for x,v in zip(q,velocity)))
    validator=CollisionValidator(model,native=native)
    assert all(validator.static_clearance(ordinary.sample(float(t)).position)[0] for t in np.linspace(0,.2,21))
    mixed=ordinary.sample(.2).position.copy()
    mixed[0]=BrakeTrajectory(ordinary.sample(0),p).sample(1.).position[0]
    assert not validator.static_clearance(mixed)[0]
    lo,hi,_,_,_=cartesian_enclosure(ordinary,.2,p)
    assert np.all(mixed>=lo) and np.all(mixed<=hi)
    certificate=validator.validate(ordinary,q)
    assert not certificate.accepted and certificate.reason=='collision_enclosure'

@pytest.mark.parametrize('value',[None,True,'time_local_union','unknown'])
def test_profile_rejects_unknown_enclosure_policy(tmp_path,value):
    raw=copy.deepcopy(SimulationProfile.load().raw);raw['brake_enclosure_policy']=value
    path=tmp_path/'profile.json';path.write_text(json.dumps(raw))
    with pytest.raises(ValueError,match='Cartesian brake enclosure policy|Invalid finite profile field'):SimulationProfile.load(path)
