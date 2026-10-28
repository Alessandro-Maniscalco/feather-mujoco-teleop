"""Full20-axis proof preserves independent existing reference expiries."""
import time
import numpy as np
import pytest
from teleop_v2.body_groups import BodyGroupPlanner,GroupProfile,GROUPS,INDICES,BodyReferenceContext,forecast
from teleop_v2.body_geometry import BodyGeometry
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.body_plant import BodyPlant
from teleop_v2.body_dynamics import DynamicsLimits
from teleop_v2.model import PROJECT
from teleop_v2.motion import JointState,MotionGenerator,BrakeTrajectory
from teleop_v2.body_polynomial_codec import encode as encode_polynomial
from teleop_v2.wheel_geometry import POLICY
from test_body_plant import inputs,PARK


@pytest.fixture(scope='module')
def rig(inputs):
    arm,_,q,_=inputs
    p=BodyMotionProfile.load(PROJECT/'profiles/body-motion-rounded-interval-prospective.json')
    dynamics=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-rounded-interval-prospective.json')
    plant=BodyPlant(arm,p,q,PARK,wheel_geometry_policy=POLICY,drive_limits=dynamics.wheels,
        timing_policy='current_reference_interval_v1',coupling_policy='measured_root_wheel_coupling_v1')
    geometry=BodyGeometry(plant.model);planner=BodyGroupPlanner(geometry,p)
    state=JointState.create(q[geometry.qids])
    contexts={name:BodyReferenceContext('hold',JointState.create(state.position[INDICES[name]]),0.,0,None,None)for name in GROUPS}
    return planner,plant,p,q,state,contexts


@pytest.mark.parametrize('group,delta',[('left',.3),('right',-.3),('head',.3),('torso',.05),('steering',.4)])
def test_each_group_proposes_useful_motion_with_all_other_groups_and_brakes_covered(rig,group,delta):
    planner,plant,p,q,state,contexts=rig;goal=state.position[INDICES[group]].copy();goal[0]+=delta
    result=planner.propose(group,contexts,goal,q,.03,submitted_ns=1_000_000_000,delay_s=.03,deadline_ns=time.monotonic_ns()+200_000_000)
    assert result is not None and result.certificate.accepted
    assert len(result.complete_body.axes)==20 and result.body_profile_identity==p.identity
    assert result.ordinary.duration==pytest.approx(.03)
    scheduled_end=result.scheduled.sample(result.scheduled.duration)
    assert max(abs(scheduled_end.velocity))<1e-9 and max(abs(scheduled_end.acceleration))<1e-9
    endpoint=result.complete_body.sample(result.complete_body.duration)
    assert max(abs(endpoint.velocity))<1e-9 and max(abs(endpoint.acceleration))<1e-9
    assert np.array_equal(result.complete_body.sample(0).position,state.position)
    assert max(abs(result.ordinary.sample(.03).position-goal))<max(abs(state.position[INDICES[group]]-goal))


def test_other_arm_original_expiry_brake_is_preserved_while_planning_a_new_left_motion(rig):
    planner,plant,p,q,state,contexts=rig;contexts=dict(contexts);right=GroupProfile(p,'right')
    origin=JointState.create(state.position[7:14]);target=origin.position.copy();target[0]+=.3
    old=MotionGenerator(right).propose(origin,target).export()
    now=1_000_000_000
    contexts['right']=BodyReferenceContext('pursuit',origin,0.,now+40_000_000,encode_polynomial(old),None,40_000_000)
    goal=state.position[:7].copy();goal[0]-=.3
    result=planner.propose('left',contexts,goal,q,.12,submitted_ns=now,delay_s=.03,deadline_ns=time.monotonic_ns()+200_000_000)
    assert result is not None and result.certificate.accepted
    brake=BrakeTrajectory(old.sample(.04),right)
    for t in np.arange(0.,result.complete_body.duration,.002):
        expected=old.sample(.03+t)if t<.01 else brake.sample(t-.01)
        observed=result.complete_body.sample(t)
        assert np.allclose(observed.position[7:14],expected.position,rtol=0,atol=1e-12)
        assert np.allclose(observed.velocity[7:14],expected.velocity,rtol=0,atol=1e-12)
    # The right reference stops from its ORIGINAL40ms boundary. The new left
    # request cannot renew it, extend pursuit or replace it with a common goal.
    assert np.allclose(result.complete_body.sample(result.complete_body.duration).position[7:14],brake.sample(brake.duration).position,atol=1e-12,rtol=0)


@pytest.mark.parametrize('other,delta',[('head',.2),('torso',.05),('steering',.3)])
def test_nonseven_axis_pursuit_and_its_original_expiry_survive_a_new_arm_plan(rig,other,delta):
    planner,plant,p,q,state,contexts=rig;contexts=dict(contexts);profile=GroupProfile(p,other)
    origin=JointState.create(state.position[INDICES[other]]);target=origin.position.copy();target[0]+=delta
    old=MotionGenerator(profile).propose(origin,target).export();now=1_000_000_000
    context=BodyReferenceContext('pursuit',origin,0.,now+60_000_000,encode_polynomial(old),None,60_000_000)
    contexts[other]=context;goal=state.position[:7].copy();goal[0]-=.3
    result=planner.propose('left',contexts,goal,q,.12,submitted_ns=now,delay_s=.03,deadline_ns=time.monotonic_ns()+200_000_000)
    assert result is not None and result.certificate.accepted
    brake=BrakeTrajectory(old.sample(.06),profile)
    for t in np.arange(0.,result.complete_body.duration,.002):
        expected=old.sample(.03+t)if t<.03 else brake.sample(t-.03)
        assert np.allclose(result.complete_body.sample(t).position[INDICES[other]],expected.position,atol=1e-12,rtol=0)
    with pytest.raises(ValueError):forecast(context,-.001,now,profile)


def test_wrong_group_missing_context_or_expired_worker_cannot_create_a_plan(rig):
    planner,plant,p,q,state,contexts=rig;goal=state.position[:7]
    assert planner.propose('left',contexts,goal,q,.03,submitted_ns=0,delay_s=0.,deadline_ns=time.monotonic_ns())is None
    for bad in ('wheels','unknown'):
        with pytest.raises(ValueError):planner.propose(bad,contexts,goal,q,.03,submitted_ns=0,delay_s=0.,deadline_ns=time.monotonic_ns()+200_000_000)
    with pytest.raises(ValueError):planner.propose('left',{'left':contexts['left']},goal,q,.03,submitted_ns=0,delay_s=0.,deadline_ns=time.monotonic_ns()+200_000_000)
