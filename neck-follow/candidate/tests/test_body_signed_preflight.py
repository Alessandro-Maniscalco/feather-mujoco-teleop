"""Whole-horizon signed-first proof, unchanged limits and hard deadlines."""
import time
from types import SimpleNamespace
import numpy as np
import pytest
from teleop_v2.motion import PolynomialPhase,PolynomialTrajectory,MotionGenerator,BrakeTrajectory
from test_body_groups import rig,inputs


def static_path(rig):
    single,_,p,q,state,_=rig
    path=PolynomialTrajectory(.08,tuple((PolynomialPhase(.08,float(x),0.,0.,0.),)for x in state.position))
    return single.validator,p,q,path


def moving_path(rig):
    single,_,p,q,state,_=rig;goal=state.position.copy();goal[0]+=.03
    path=MotionGenerator(p).propose(state,goal).export()
    ordinary=path.slice(0.,min(.08,path.duration))
    return single.validator,p,q,ordinary.then(BrakeTrajectory(ordinary.sample(ordinary.duration),p).export())


def test_zero_motion_keeps_original_absolute_proof_without_signed_work(rig,monkeypatch):
    import teleop_v2.brake_enclosure as enclosure
    validator,p,q,path=static_path(rig)
    def forbidden(*a,**kw):raise AssertionError('Static proof must keep its original absolute query')
    monkeypatch.setattr(enclosure,'cartesian_enclosure',forbidden)
    proof=validator.validate_scheduled(path,q,deadline_ns=time.monotonic_ns()+500_000_000)
    assert proof.accepted and '/signed-'not in proof.backend


def test_body_preflight_proves_one_full_twenty_axis_union(rig,monkeypatch):
    import teleop_v2.brake_enclosure as enclosure
    validator,p,q,path=moving_path(rig);calls=[];original=enclosure.cartesian_enclosure
    def record(actual,horizon,profile,**kw):
        result=original(actual,horizon,profile,**kw)
        calls.append((actual,horizon,profile,kw,result));return result
    monkeypatch.setattr(enclosure,'cartesian_enclosure',record)
    proof=validator.validate_scheduled(path,q,deadline_ns=time.monotonic_ns()+500_000_000)
    assert proof.accepted and proof.backend.endswith('/signed-interval-cartesian-v2')
    assert len(calls)==1 and calls[0][0]is path and calls[0][1]==path.duration
    assert calls[0][3]['interval_s']==.05 and len(calls[0][4][0])==20
    assert proof.horizon_s==path.duration and proof.minimum_margin_m>=0


def test_a_conservative_signed_box_failure_retains_original_absolute_proof(rig,monkeypatch):
    import teleop_v2.brake_enclosure as enclosure
    validator,p,q,path=moving_path(rig);original=enclosure.cartesian_enclosure;calls=[]
    def wider(*a,**kw):
        lo,hi,dt,travel,peak=original(*a,**kw);calls.append(1)
        # A deliberately unusable enclosure is inconclusive, never permission.
        return p.lower-1.,p.upper+1.,dt,travel,peak
    monkeypatch.setattr(enclosure,'cartesian_enclosure',wider)
    proof=validator.validate_scheduled(path,q,deadline_ns=time.monotonic_ns()+500_000_000)
    assert proof.accepted and '/signed-'not in proof.backend and len(calls)==1


@pytest.mark.parametrize('fault',['velocity','acceleration','jerk','reserve','collision','nan_origin','wrong_origin','expired'])
def test_preflight_cannot_bypass_original_numeric_geometry_or_deadline_gate(rig,monkeypatch,fault):
    validator,p,q,path=moving_path(rig);q=q.copy();axes=list(path.axes)
    if fault in('velocity','acceleration','jerk'):
        v,a,j=({'velocity':(2*p.motion_velocity[0],0.,0.),'acceleration':(0.,2*p.reference_acceleration[0],0.),'jerk':(0.,0.,2*p.reference_jerk[0])}[fault])
        axes[0]=(PolynomialPhase(path.duration,float(axes[0][0].position),v,a,j),)
        path=PolynomialTrajectory(path.duration,tuple(axes))
        # Use the ordinary entry so its nonzero endpoint is legal; the exact
        # same _validate derivative guard must reject before any geometry.
        proof=validator.validate(path,q,horizon_s=.08,deadline_ns=time.monotonic_ns()+500_000_000)
        assert not proof.accepted and proof.reason=='reference_derivative_limit';return
    if fault=='reserve':
        axes[1]=(PolynomialPhase(path.duration,float(p.upper[1]+.01),0.,0.,0.),);path=PolynomialTrajectory(path.duration,tuple(axes))
    if fault=='collision':monkeypatch.setattr(validator,'_clearance',lambda *a:(False,-.01,1))
    if fault=='nan_origin':q[0]=np.nan
    if fault=='wrong_origin':q=q[:-1]
    if fault in('nan_origin','wrong_origin'):
        with pytest.raises(ValueError):validator.validate_scheduled(path,q)
        return
    proof=validator.validate_scheduled(path,q,deadline_ns=time.monotonic_ns()+(-1 if fault=='expired'else 500_000_000))
    assert not proof.accepted
    assert proof.reason=={'reserve':'joint_or_brake_envelope','collision':'collision_enclosure','expired':'validation_deadline'}[fault]


@pytest.mark.parametrize('offset',[-1,0,1])
def test_signed_geometry_finishes_strictly_before_the_same_absolute_deadline(rig,monkeypatch,offset):
    import teleop_v2.planner as planner
    import teleop_v2.brake_enclosure as enclosure
    validator,p,q,path=moving_path(rig);clock=SimpleNamespace(now=10)
    clock.monotonic_ns=lambda:clock.now
    actual=validator._clearance
    def finish(*a):
        # Real geometry gets a bounded component allowance; only the outer
        # proof completion boundary uses this explicit deterministic clock.
        previous=validator.deadline_ns
        validator.deadline_ns=time.monotonic_ns()+500_000_000
        try:result=actual(*a)
        finally:validator.deadline_ns=previous
        clock.now=100+offset;return result
    monkeypatch.setattr(planner,'time',clock);monkeypatch.setattr(enclosure,'time',clock)
    monkeypatch.setattr(validator,'_clearance',finish)
    proof=validator.validate_scheduled(path,q,deadline_ns=100)
    assert proof.accepted is(offset<0)
    assert proof.elapsed_ns==90+offset
    if offset>=0:assert proof.reason=='validation_deadline'


@pytest.mark.parametrize('native',[False,True])
def test_signed_preflight_still_rejects_mixed_time_independent_arm_collision(native):
    from test_brake_enclosure import independently_stopping_model
    from teleop_v2.planner import CollisionValidator
    model=independently_stopping_model();q=np.zeros(14);q[0]=.0145;q[3],q[10]=-1.,1.
    velocity=np.zeros(14);velocity[[0,7]]=.005
    path=PolynomialTrajectory(.2,tuple((PolynomialPhase(.2,float(x),float(v),0.,0.),)for x,v in zip(q,velocity)))
    validator=CollisionValidator(model,native=native);validator.brake_preflight_intervals=(.05,)
    assert all(validator.static_clearance(path.sample(float(t)).position)[0]for t in np.linspace(0,.2,21))
    proof=validator.validate(path,q)
    assert not proof.accepted and proof.reason=='collision_enclosure'


def test_interior_turn_and_return_cannot_take_the_static_path(rig,monkeypatch):
    import teleop_v2.brake_enclosure as enclosure
    validator,p,q,hold=static_path(rig);phases=[];position=float(hold.axes[0][0].position);velocity=acceleration=0.
    for duration,jerk in ((.04,10.),(.08,-10.),(.04,10.),(.04,-10.),(.08,10.),(.04,-10.)):
        phase=PolynomialPhase(duration,position,velocity,acceleration,jerk);phases.append(phase)
        position,velocity,acceleration=phase.sample(duration)
    duration=sum(x.duration for x in phases)
    path=PolynomialTrajectory(duration,(tuple(phases),*tuple((PolynomialPhase(duration,float(axis[0].position),0.,0.,0.),)for axis in hold.axes[1:])))
    assert abs(path.sample(0).position[0]-path.sample(duration).position[0])<1e-12
    assert max(abs(path.sample(0).velocity))==0 and max(abs(path.sample(duration).velocity))<1e-12
    assert path.extrema()[2][0]>.001
    calls=[];original=enclosure.cartesian_enclosure
    def record(*a,**kw):calls.append(a[1]);return original(*a,**kw)
    monkeypatch.setattr(enclosure,'cartesian_enclosure',record)
    proof=validator.validate_scheduled(path,q,deadline_ns=time.monotonic_ns()+500_000_000)
    assert proof.accepted and proof.backend.endswith('/signed-interval-cartesian-v2')
    assert calls==[duration] and proof.horizon_s==duration
