"""Exact lazy forecast origins; no authority, owner loop or timing-pass claim."""
from dataclasses import replace
import time
import numpy as np
import pytest
from teleop_v2.motion import JointState,MotionGenerator,BrakeTrajectory
from teleop_v2.body_groups import BodyReferenceContext,GroupProfile,GROUPS,_predict_executor
from teleop_v2.body_batch import BodyBatchPlanner,GroupTarget
from teleop_v2.body_references import BodyReferences
from teleop_v2.body_polynomial_codec import encode
from teleop_v2.runtime import future_path
from test_body_groups import rig,inputs


@pytest.mark.parametrize('name',('left','head','torso'))
@pytest.mark.parametrize('mode',('hold','braking','pursuit','expired_pursuit','zero_budget'))
@pytest.mark.parametrize('delay',(0.,.002,.03,.06))
def test_exact_origin_matches_legacy_full_forecast_across_expiry_brake_and_phase_boundaries(rig,name,mode,delay):
    from teleop_v2.body_groups import _forecast_origin
    _,_,body,_,initial,_=rig
    profile=GroupProfile(body,name);now=1_000_000_000
    from teleop_v2.body_groups import INDICES
    position=initial.position[INDICES[name]].copy();zero=JointState.create(position)
    if mode=='hold':
        context=BodyReferenceContext('hold',zero,0.,0,None,None)
    elif mode=='braking':
        state=JointState.create(position,np.asarray(profile.reference_velocity)*.1,np.asarray(profile.reference_acceleration)*.1)
        brake=BrakeTrajectory(state,profile);elapsed=min(.011,brake.duration/3)
        context=BodyReferenceContext('braking',brake.sample(elapsed),elapsed,now+20_000_000,None,state)
    else:
        target=position.copy();target[0]+=.001 if name=='torso'else .12
        path=MotionGenerator(profile).propose(zero,target).export()
        ordinary=path.slice(0.,min(.17,path.duration))
        full=ordinary.then(BrakeTrajectory(ordinary.sample(ordinary.duration),profile).export())
        elapsed=min(.019,ordinary.duration/3)
        deadline=now-1 if mode=='expired_pursuit'else now+23_000_000
        budget=0 if mode=='zero_budget'else 80_000_000
        context=BodyReferenceContext('pursuit',full.sample(elapsed),elapsed,deadline,encode(full),None,budget)
    executor=_predict_executor(context,delay,now,profile);at=now+round(delay*1e9)
    before=future_path(executor,0.,at).sample(0.)
    after=_forecast_origin(executor,at)
    for key in ('position','velocity','acceleration'):
        assert getattr(before,key).tobytes()==getattr(after,key).tobytes(),(name,mode,delay,key)


def test_no_complete_old_forecast_is_built_for_newly_targeted_groups(rig,monkeypatch):
    import teleop_v2.body_groups as groups
    import teleop_v2.body_batch as batch
    single,plant,p,q,initial,_=rig
    refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    contexts=dict(refs.snapshot(now,.03).contexts)
    planner=BodyBatchPlanner(single.geometry,p);calls=[];original=groups.future_path
    def counted(executor,delay,at):
        calls.append(len(executor.state.position));return original(executor,delay,at)
    monkeypatch.setattr(groups,'future_path',counted);monkeypatch.setattr(batch,'future_path',counted,raising=False)
    prediction=planner.predict(contexts,now,.03)
    assert calls==[],'The full old path is unused until the target groups are known'
    targets={'head':GroupTarget('position',tuple(float(x)for x in(initial.position[14:16]+[.1,-.1])),.17),
             'torso':GroupTarget('velocity',(.01,),.17)}
    plans=planner.propose(contexts,targets,q,submitted_ns=now,delay_s=.03,
        deadline_ns=time.monotonic_ns()+500_000_000,prediction=prediction)
    assert plans is not None,planner.last_attempts
    assert calls==[7,7,3]  # Complete original left/right/steering paths remain.
    assert all(len(plan.complete_body.axes)==20 and plan.certificate.accepted for plan in plans)


def test_target_origin_preserves_original_expiry_brake_state_rejection(rig):
    # A corrupted owned descriptor has a valid origin but an impossible old
    # expiry state. Removing unused export work must not remove its guard.
    from teleop_v2.body_groups import _forecast_origin
    from teleop_v2.motion import PolynomialTrajectory,PolynomialPhase
    _,_,body,_,initial,_=rig
    profile=GroupProfile(body,'left');q=initial.position[:7];now=1_000_000_000
    axes=tuple((PolynomialPhase(.04,float(x),0.,0.,0.),
                PolynomialPhase(.16,float(x),0.,0.,160.))for x in q)
    path=PolynomialTrajectory(.2,axes)
    context=BodyReferenceContext('pursuit',path.sample(0.),0.,now+100_000_000,encode(path),None,100_000_000)
    executor=_predict_executor(context,0.,now,profile)
    with pytest.raises(ValueError,match='brake reserve'):
        future_path(executor,0.,now)
    with pytest.raises(ValueError,match='brake reserve'):
        _forecast_origin(executor,now)


def test_target_origin_preserves_combined_old_phase_count_rejection(rig):
    from teleop_v2.body_groups import _forecast_origin
    from teleop_v2.motion import PolynomialTrajectory,PolynomialPhase
    _,_,body,_,initial,_=rig
    profile=GroupProfile(body,'left');q=initial.position[:7];now=1_000_000_000
    dt=.2/32;velocity=.1
    axes=tuple(tuple(PolynomialPhase(dt,float(x)+velocity*dt*i,velocity,0.,0.)
                     for i in range(32))for x in q)
    path=PolynomialTrajectory(.2,axes)
    context=BodyReferenceContext('pursuit',path.sample(0.),0.,now+190_000_000,encode(path),None,200_000_000)
    executor=_predict_executor(context,0.,now,profile)
    with pytest.raises(ValueError,match='Invalid polynomial phases'):
        future_path(executor,0.,now)
    with pytest.raises(ValueError,match='Invalid polynomial phases'):
        _forecast_origin(executor,now)
