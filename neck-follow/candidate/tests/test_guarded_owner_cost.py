"""Exact guard result/bound reuse; freshness and measured checks never cached."""
from dataclasses import replace
import numpy as np
import pytest
from region_guard_fixture import objects
from teleop_v2.motion import JointState
from teleop_v2.region_stopping_guard import RegionGuard
# This test's portable oracle is the independent original numerical predicates,
# not a production copy of the entire old implementation.
def args(state,wheel,origin,ctx):
    return dict(wheel_reference=wheel,measured_wheels=wheel,next_wheels=wheel,origin_qpos=origin,
        now_ns=1000000000,measurement_ns=1000000000,context=ctx,ordinary_groups=(),mode="brake")

@pytest.mark.parametrize("loss",["position","velocity","acceleration","wheel_v","wheel_a","tilt","height","context","stale","future"])
def test_warm_identical_bounds_never_reuse_measured_context_or_clock_acceptance(loss):
    p,w,q,ctx,origin,cert,g,state,wheel=objects(reaction=.002)
    kw=args(state,wheel,origin,ctx)
    assert g.assess(state,state,state,**kw).accepted
    assert g.assess(state,state,state,**kw).accepted
    measured=state
    if loss=="position":
        measured=JointState.create(q+p.tracking_error*2)
        kw["origin_qpos"]=origin.copy();kw["origin_qpos"][list(cert.qpos_ids)]=measured.position
    elif loss=="velocity":measured=JointState.create(q,p.motion_velocity*2)
    elif loss=="acceleration":measured=JointState.create(q,np.zeros(20),p.array("acceleration")*2)
    elif loss=="wheel_v":kw["measured_wheels"]=JointState.create(wheel.position,[99.,0.,0.])
    elif loss=="wheel_a":kw["measured_wheels"]=JointState.create(wheel.position,[0.,0.,0.],[999.,0.,0.])
    elif loss=="tilt":kw["origin_qpos"]=origin.copy();kw["origin_qpos"][3:7]=[np.cos(.001),np.sin(.001),0,0]
    elif loss=="height":kw["origin_qpos"]=origin.copy();kw["origin_qpos"][2]+=.001
    elif loss=="context":kw["context"]=replace(ctx,configuration="f"*64)
    elif loss=="stale":kw["measurement_ns"]-=250000001
    elif loss=="future":kw["measurement_ns"]+=1
    assert not g.assess(state,measured,state,**kw).accepted

def test_wheel_cache_exact_q_v_a_reaction_identity_and_bounded_immutable_results():
    p,w,q,ctx,origin,cert,g,state,wheel=objects(reaction=.002)
    calls=[];reserve=g._reserve
    def count(*a,**kw):calls.append((a,kw));return reserve(*a,**kw)
    g._reserve=count
    a=g._wheel_stop(wheel.position,wheel.velocity,wheel.acceleration,0.)
    assert g._wheel_stop(wheel.position.copy(),wheel.velocity.copy(),wheel.acceleration.copy(),0.)is a
    assert len(calls)==1
    for axis in range(3):
        values=[wheel.position.copy(),wheel.velocity.copy(),wheel.acceleration.copy()]
        values[axis][0]=np.nextafter(values[axis][0],1.)
        g._wheel_stop(*values,0.)
    g._wheel_stop(wheel.position,wheel.velocity,wheel.acceleration,.002)
    assert len(calls)==5
    g._wheel_stop(wheel.position,wheel.velocity,wheel.acceleration,0.,ordinary=True)
    assert len(calls)==6
    assert all(key[0]==w.identity for key in g._wheel_stop_cache)
    with pytest.raises(ValueError):a.lower[0]=1
    for i in range(30):g._wheel_stop(np.array([float(i),0,0]),wheel.velocity,wheel.acceleration,0.)
    assert len(g._wheel_stop_cache)==16

def test_stationary_fast_path_requires_exact_next_q_v_a_and_no_pursuing_group():
    p,w,q,ctx,origin,cert,g,state,wheel=objects(reaction=.002)
    kw=args(state,wheel,origin,ctx);calls=[];contains=g._contains
    def count(*a,**k):calls.append(1);return contains(*a,**k)
    g._contains=count
    assert g.assess(state,state,state,**kw).accepted and len(calls)==1
    for field in("position","velocity","acceleration"):
        values=[state.position.copy(),state.velocity.copy(),state.acceleration.copy()]
        values[("position","velocity","acceleration").index(field)][0]=np.nextafter(values[("position","velocity","acceleration").index(field)][0],1.)
        calls.clear();assert g.assess(state,state,JointState.create(*values),**kw).accepted
        assert len(calls)==2
    calls.clear();kw.update(mode="ordinary",ordinary_groups=("left",))
    assert g.assess(state,state,state,**kw).accepted and len(calls)==2

def test_static_next_jump_and_wrong_committed_program_cannot_use_stationary_reuse():
    from teleop_v2.committed_brake import CommittedBrake
    p,w,q,ctx,origin,cert,g,state,wheel=objects(reaction=.002);kw=args(state,wheel,origin,ctx)
    jump=q.copy();jump[0]+=.1
    assert g.assess(state,state,JointState.create(jump),**kw).reason=="next_reference_not_jerk_continuous"
    b=CommittedBrake.from_state("left",JointState.create(q[:7],[.3,0,0,0,0,0,0]),p,ctx)
    assert not g.assess(state,state,state,executing_brakes={"left":(b,0.)},**kw).accepted

def test_scalar_cross_retains_original_yaw_tilt_height_and_roundoff_boundaries():
    import math
    from scipy.spatial.transform import Rotation
    p,w,q,ctx,origin,cert,g,state,wheel=objects(reaction=.002)
    def original(qpos):
        if abs(qpos[3:7]@qpos[3:7]-1)>1e-8:return False
        def normal(x):
            w,a,b,c=map(float,x[3:7]);return np.array((2*(a*c-w*b),2*(b*c+w*a),1-2*(a*a+b*b)))
        a,b=normal(origin),normal(qpos)
        tilt=math.atan2(float(np.linalg.norm(np.cross(a,b))),float(a@b))
        return bool(abs(qpos[2]-origin[2])<=cert.root_translation_error and tilt<=cert.root_rotation_error)
    tested=0
    for yaw in np.linspace(-math.pi,math.pi,17):
        for tilt in(0.,np.nextafter(cert.root_rotation_error,0.),cert.root_rotation_error,
                np.nextafter(cert.root_rotation_error,1.),.001):
            r=Rotation.from_rotvec((0.,0.,float(yaw)))*Rotation.from_rotvec((float(tilt),0.,0.))
            for z in(0.,np.nextafter(cert.root_translation_error,0.),cert.root_translation_error,
                    np.nextafter(cert.root_translation_error,1.),.001):
                pos=origin.copy();quat=r.as_quat();pos[3:7]=np.r_[quat[3],quat[:3]];pos[2]+=z
                assert g._root_valid(pos)==original(pos);tested+=1
    assert tested==425

def test_body_transition_refusal_precedes_malformed_next_wheel_as_before():
    from types import SimpleNamespace
    p,w,q,ctx,origin,cert,g,state,wheel=objects(reaction=.002);kw=args(state,wheel,origin,ctx)
    jump=q.copy();jump[0]+=.1
    kw["next_wheels"]=SimpleNamespace(position=[],velocity=[],acceleration=[])
    decision=g.assess(state,state,JointState.create(jump),**kw)
    assert not decision.accepted and decision.brake_valid
    assert decision.reason=="next_reference_not_jerk_continuous"
