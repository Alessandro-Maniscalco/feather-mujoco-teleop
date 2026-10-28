"""Worker prediction must match the unchanged owner executor, byte for byte."""
from dataclasses import replace
from types import SimpleNamespace
import pickle
import numpy as np
import pytest
from teleop_v2 import body_groups as groups
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.model import PROJECT
from teleop_v2.motion import JointState,ReferenceExecutor,MotionGenerator,BrakeTrajectory,PolynomialTrajectory,PolynomialPhase
from teleop_v2.body_polynomial_codec import encode

NOW=1_000_000_000

@pytest.fixture(scope="module")
def body():
    return BodyMotionProfile.load(PROJECT/"profiles/body-motion-owner40-v070-prospective.json")

def make_context(profile,mode,*,deadline=NOW+23_000_000,budget=80_000_000):
    position=(profile.lower+profile.upper)/2
    initial=JointState.create(position)
    if mode=="hold":return groups.BodyReferenceContext("hold",initial,0.,0,None,None)
    if mode=="braking":
        initial=JointState.create(position,profile.reference_velocity*.1,profile.reference_acceleration*.1)
        path=BrakeTrajectory(initial,profile);elapsed=min(.011,path.duration/3)
        return groups.BodyReferenceContext("braking",path.sample(elapsed),elapsed,deadline,None,initial)
    if mode=="terminal":
        path=PolynomialTrajectory(.005999999999,tuple((PolynomialPhase(.005999999999,float(q),0.,0.,0.),)for q in position))
        elapsed=0.
    else:
        goal=position.copy();goal[0]+=.002 if profile.group=="torso"else .12
        path=MotionGenerator(profile).propose(initial,goal).export();elapsed=min(.019,path.duration/3)
    return groups.BodyReferenceContext("pursuit",path.sample(elapsed),elapsed,
        NOW-1 if mode=="expired"else deadline,encode(path),None,0 if mode=="zero_budget"else budget)

def owner_prediction(context,delay,submitted,profile):
    decoded=groups._context_executor(context,delay,submitted,profile)
    owner=ReferenceExecutor(context.state.position,profile)
    owner.state=JointState.create(context.state.position,context.state.velocity,context.state.acceleration)
    owner.path=decoded.path;owner.mode=context.mode;owner.elapsed=context.elapsed_s
    owner.deadline_ns=context.deadline_ns;owner.pursuit_budget_ns=context.pursuit_budget_ns
    dt=profile.raw["physics_period_s"];steps=round(delay/dt)
    if abs(steps*dt-delay)>1e-10:raise ValueError("whole_activation_physics_quanta_required")
    for step in range(steps):
        if owner.mode=="hold":break
        owner.advance(dt,submitted+round((step+1)*dt*1e9))
    return owner

def check(context,delay,profile):
    before=pickle.dumps(context,protocol=5)
    expected=owner_prediction(context,delay,NOW,profile)
    actual=groups._predict_executor(context,delay,NOW,profile)
    a=groups.reference_context(actual,context.path_bytes);b=groups.reference_context(expected,context.path_bytes)
    assert pickle.dumps(a,protocol=5)==pickle.dumps(b,protocol=5)
    assert pickle.dumps(context,protocol=5)==before
    assert a.deadline_ns==b.deadline_ns and a.pursuit_budget_ns==b.pursuit_budget_ns
    return actual

@pytest.mark.parametrize("name",groups.GROUPS)
@pytest.mark.parametrize("mode",("hold","pursuit","braking","terminal","expired","zero_budget"))
@pytest.mark.parametrize("delay",(0.,.002,.02,.04,.16))
def test_all_group_modes_and_activation_leads_match_actual_owner_law(body,name,mode,delay):
    profile=groups.GroupProfile(body,name);check(make_context(profile,mode),delay,profile)

@pytest.mark.parametrize("name",("left","head","torso"))
@pytest.mark.parametrize("deadline_offset",(-1,0,1,1_999_999,2_000_000,2_000_001,9_999_999,10_000_000,10_000_001,39_999_999,40_000_000,40_000_001))
@pytest.mark.parametrize("budget",(0,2_000_000,8_000_000,80_000_000))
def test_every_original_expiry_and_budget_boundary_matches_owner(body,name,deadline_offset,budget):
    profile=groups.GroupProfile(body,name)
    context=make_context(profile,"pursuit",deadline=NOW+deadline_offset,budget=budget)
    # Every intermediate activation, not only the final state.
    for delay in(.002,.01,.04,.16):check(context,delay,profile)

@pytest.mark.parametrize("name",groups.GROUPS)
def test_prediction_copies_state_and_brake_aliases_and_never_caches_between_calls(body,name):
    profile=groups.GroupProfile(body,name);context=make_context(profile,"braking")
    before=pickle.dumps(context,protocol=5);first=check(context,.04,profile);second=check(context,.04,profile)
    first.state.position.flags.writeable=True;first.state.position[0]+=.1
    assert pickle.dumps(context,protocol=5)==before
    assert not np.array_equal(first.state.position,second.state.position)
    context.state.position.flags.writeable=True;context.state.position[0]=float("nan")
    with pytest.raises(ValueError):groups._predict_executor(context,.04,NOW,profile)

@pytest.mark.parametrize("mutation",("wrong_state","nan_state","missing_budget","negative_budget","large_budget","bool_deadline","extra_elapsed","wrong_path","bad_phase","fractional_quantum"))
def test_malformed_contexts_keep_fail_closed_behavior(body,mutation):
    profile=groups.GroupProfile(body,"left");context=make_context(profile,"pursuit");delay=.04
    if mutation=="wrong_state":context=replace(context,state=JointState.create(context.state.position+.01))
    elif mutation=="nan_state":
        context.state.position.flags.writeable=True;context.state.position[0]=float("nan")
    elif mutation=="missing_budget":context=replace(context,pursuit_budget_ns=None)
    elif mutation=="negative_budget":context=replace(context,pursuit_budget_ns=-1)
    elif mutation=="large_budget":context=replace(context,pursuit_budget_ns=200_000_001)
    elif mutation=="bool_deadline":context=replace(context,deadline_ns=True)
    elif mutation=="extra_elapsed":context=replace(context,elapsed_s=100.)
    elif mutation=="wrong_path":context=replace(context,path_bytes=b"wrong")
    elif mutation=="bad_phase":context=replace(context,path_bytes=context.path_bytes[:-1])
    else:delay=.003
    for function in(owner_prediction,groups._predict_executor):
        with pytest.raises(ValueError):function(context,delay,NOW,profile)

def test_lazy_predictor_preserves_owner_step_limit(body):
    profile=groups.GroupProfile(body,"left");context=make_context(profile,"pursuit")
    bad=SimpleNamespace(names=profile.names,raw=dict(profile.raw,physics_period_s=.05))
    for function in(owner_prediction,groups._predict_executor):
        with pytest.raises(ValueError,match="Invalid executor step"):function(context,.05,NOW,bad)

def test_expiry_materializes_exact_preceding_state_before_unsafe_brake_rejection(body):
    profile=groups.GroupProfile(body,"left");position=(profile.lower+profile.upper)/2
    axes=tuple((PolynomialPhase(.04,float(q),0.,0.,0.),PolynomialPhase(.16,float(q),0.,0.,160.))for q in position)
    path=PolynomialTrajectory(.2,axes)
    context=groups.BodyReferenceContext("pursuit",path.sample(0.),0.,NOW+100_000_000,encode(path),None,200_000_000)
    for function in(owner_prediction,groups._predict_executor):
        with pytest.raises(ValueError,match="brake reserve"):function(context,.16,NOW,profile)

def test_discarded_intermediate_polynomial_samples_are_not_evaluated(body,monkeypatch):
    profile=groups.GroupProfile(body,"left");context=make_context(profile,"pursuit",deadline=NOW+200_000_000)
    sample=PolynomialTrajectory.sample;calls=[]
    def counted(self,t):calls.append(t);return sample(self,t)
    monkeypatch.setattr(PolynomialTrajectory,"sample",counted)
    groups._predict_executor(context,.04,NOW,profile)
    assert len(calls)==3  # Shape/original-state validation, then only the final state.

@pytest.mark.parametrize("mode",("pursuit","braking"))
def test_extreme_finite_descriptors_keep_every_original_sampling_check(body,monkeypatch,mode):
    profile=groups.GroupProfile(body,"left")
    position=np.full(7,1e100);initial=JointState.create(position)
    if mode=="pursuit":
        path=PolynomialTrajectory(.1,tuple((PolynomialPhase(.1,float(q),0.,0.,0.),)for q in position))
        context=groups.BodyReferenceContext("pursuit",initial,0.,NOW+200_000_000,encode(path),None,80_000_000)
        kind=PolynomialTrajectory
    else:
        initial=JointState.create(position,profile.reference_velocity*.1,profile.reference_acceleration*.1)
        path=BrakeTrajectory(initial,profile);elapsed=.002
        context=groups.BodyReferenceContext("braking",path.sample(elapsed),elapsed,NOW+200_000_000,None,initial)
        kind=BrakeTrajectory
    expected=owner_prediction(context,.04,NOW,profile);calls=[];sample=kind.sample
    def counted(self,t):calls.append(t);return sample(self,t)
    monkeypatch.setattr(kind,"sample",counted)
    actual=groups._predict_executor(context,.04,NOW,profile)
    assert len(calls)==22
    assert pickle.dumps(groups.reference_context(actual,context.path_bytes),protocol=5)==pickle.dumps(
        groups.reference_context(expected,context.path_bytes),protocol=5)
