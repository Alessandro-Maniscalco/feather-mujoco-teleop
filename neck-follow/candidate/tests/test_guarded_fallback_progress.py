"""R09/R16-R18: bounded fallback removes pursuit despite inactive cell blame."""
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest
from region_guard_fixture import objects
from teleop_v2.body_groups import GROUPS,INDICES
from teleop_v2.motion import JointState,BrakeTrajectory
from teleop_v2.qualified_region import RegionGuard
from teleop_v2.simple_body_runtime import SimpleBodyRuntime
from teleop_v2.target_references import TargetBodyReferences,TargetWheelReferences


def synthetic_boundary(*,coupled=False):
    p,w,q,ctx,origin,cert,guard,_,wheel=objects(reaction=.065)
    velocity=np.zeros(20);velocity[0]=velocity[7]=.2;velocity[14]=.1
    state=JointState.create(q,velocity)
    body=TargetBodyReferences(state,p);wheels=TargetWheelReferences(wheel,w)
    head=body._refs["head"];head._brake=BrakeTrajectory(head.state,head.profile);head.mode="braking"
    for group in("left","right"):
        target=q[INDICES[group]].copy();target[0]+=.3
        body.replace(group,target,1_200_000_000,1_000_000_000)
    bindings=body.executing_brakes(ctx)
    current,_=guard._stop(body.state,(),bindings)
    candidate=body.preview(1_002_000_000)
    ordinary,_=guard._stop(body.state,("left","right"),bindings)
    future,_=guard._stop(candidate,("left","right"),bindings)
    low=np.minimum(current.lower,np.minimum(ordinary.lower,future.lower))
    high=np.maximum(current.upper,np.maximum(ordinary.upper,future.upper))
    centre=(low+high)/2;radius=(high-low)/2+p.tracking_error+1e-8
    fallback_centre=centre.copy();fallback_radius=radius.copy()
    for axis in((0,7)if coupled else(0,)):
        fallback_centre[axis]=(current.lower[axis]+current.upper[axis])/2
        fallback_radius[axis]=(current.upper[axis]-current.lower[axis])/2+p.tracking_error[axis]+.001
    # This second cell contains ordinary arms but misses the fixed head box by
    # less relative slack, so its head axis is the closest failed candidate.
    misleading_radius=radius.copy();misleading_radius[14]-=1e-5
    cert=replace(cert,centres=np.stack((fallback_centre,centre)),radii=np.stack((fallback_radius,misleading_radius)),margins=np.ones((2,1)),qualification={**cert.qualification,"method":"native-full-cartesian-cells-v1"})
    guard=RegionGuard(cert,p,w,expected_context=ctx)
    rt=SimpleBodyRuntime.__new__(SimpleBodyRuntime);rt.body=body;rt.wheels=wheels
    rt.plant=SimpleNamespace(revision=0);rt._region_holds={};rt.stats=dict(guard_refusals=0,brake_fallbacks=0)
    rt.supervisor=SimpleNamespace(_last_now_ns=1_000_000_000,_brake=lambda *a,**kw:None)
    rt.events=[];rt._record=rt.events.append;rt._request_region=lambda *a:None
    rt.external_fault=lambda *a:rt.events.append(dict(fault=a));checks=[]
    def assess(next_body,next_wheels,now_ns,*,braking_groups=()):
        ordinary=tuple(n for n in GROUPS if body.mode(n)=="pursuit"and n not in braking_groups)
        root=origin.copy();root[list(cert.qpos_ids)]=body.state.position
        decision=guard.assess(body.state,body.state,next_body,wheel_reference=wheels.state,measured_wheels=wheels.state,next_wheels=next_wheels,origin_qpos=root,now_ns=now_ns,measurement_ns=now_ns,context=ctx,mode="ordinary"if ordinary else"brake",ordinary_groups=ordinary,executing_brakes=body.executing_brakes(ctx))
        checks.append((ordinary,braking_groups,decision));return decision
    rt._assess=assess
    return rt,guard,ctx,checks


@pytest.mark.parametrize("coupled",(False,True))
def test_real_guard_inactive_head_blame_progresses_to_proved_fallback(coupled):
    rt,guard,ctx,checks=synthetic_boundary(coupled=coupled)
    original=rt.body._refs["head"]._brake;deadline=rt.body.deadline("right")
    end,wend,decision=rt._next_guarded(1_002_000_000)
    assert checks[0][2].affected_groups==("head",)
    assert not checks[0][2].accepted and checks[0][2].brake_valid
    assert decision.accepted and decision.brake_valid
    assert rt.body.mode("left")=="braking"
    assert rt.body.mode("right")==("braking"if coupled else"pursuit")
    assert rt.body._refs["head"]._brake is original
    assert rt.body.deadline("right")==deadline
    assert len(checks)<=4 and not any("fault"in e for e in rt.events)
    rt.body.adopt(1_002_000_000);rt.wheels.adopt(1_002_000_000)
    assert np.array_equal(rt.body.state.position,end.position)
    if coupled:
        # Complete the same bound programmes, including their end-of-brake Hold.
        for i in range(1,300):
            _,_,decision=rt._next_guarded(1_002_000_000+i*2_000_000)
            assert decision.accepted
            rt.body.adopt(1_002_000_000+i*2_000_000);rt.wheels.adopt(1_002_000_000+i*2_000_000)
            if rt.body.at_rest:break
        assert rt.body.at_rest and i<299


@pytest.mark.parametrize("group",(*GROUPS,"wheels"))
def test_inactive_blame_can_revoke_each_actual_channel_without_renewal(group):
    rt,guard,ctx,checks=synthetic_boundary(coupled=True)
    # Isolate owner channel selection; geometry/numerics use the real guard above.
    rt.body.brake();now=1_000_000_000
    if group=="wheels":rt.wheels.replace((.1,.1,.1),now+200_000_000,now)
    else:
        target=rt.body.state.position[INDICES[group]].copy();target[0]+=.001
        rt.body.replace(group,target,now+200_000_000,now)
    before={n:rt.body.deadline(n)for n in GROUPS};wheel_deadline=rt.wheels.reference.deadline_ns;calls=[]
    def assess(nb,nw,at,**kw):
        ordinary=any(rt.body.mode(n)=="pursuit"for n in GROUPS)or rt.wheels.reference.mode=="pursuit"
        calls.append(ordinary)
        return SimpleNamespace(accepted=not ordinary,reason="inactive_axis_blame",brake_valid=True,affected_groups=("left"if group=="head"else"head",),cell_id=0,minimum_margin_m=0.)
    rt._assess=assess
    assert rt._next_guarded(now+2_000_000)[2].accepted
    assert calls==[True,False]
    assert all(rt.body.mode(n)!="pursuit"for n in GROUPS)and rt.wheels.reference.mode!="pursuit"
    assert before=={n:rt.body.deadline(n)for n in GROUPS}and rt.wheels.reference.deadline_ns==wheel_deadline


def test_unproved_fallback_still_faults_before_reference_adoption():
    rt,guard,ctx,checks=synthetic_boundary()
    state=rt.body.state;step=rt.body._step_index
    rt._assess=lambda *a,**kw:SimpleNamespace(accepted=False,brake_valid=False,reason="context_invalidated")
    with pytest.raises(RuntimeError,match="motion_guard_fallback_exhausted"):
        rt._next_guarded(1_002_000_000)
    assert rt.body.state is state and rt.body._step_index==step
    assert any("fault"in e for e in rt.events)


def test_new_target_after_completed_fallback_preserves_state_and_its_own_deadline():
    rt,guard,ctx,checks=synthetic_boundary(coupled=True)
    now=1_000_000_000
    for _ in range(300):
        now+=2_000_000
        rt._next_guarded(now);rt.body.adopt(now);rt.wheels.adopt(now)
        if rt.body.at_rest:break
    assert rt.body.at_rest
    original=rt.body.state
    target=original.position[INDICES["left"]].copy();target[0]+=.00001
    deadline=now+200_000_000
    rt.body.replace("left",target,deadline,now)
    for name in("position","velocity","acceleration"):
        assert np.array_equal(getattr(rt.body.state,name),getattr(original,name))
    # The tight stopping cell permits Hold while this new ordinary reserve
    # remains unavailable. Neither refusal nor a later cell renews its source.
    assert rt._next_guarded(now+2_000_000)[2].accepted
    assert rt.body.mode("left")=="hold"and rt.body.deadline("left")==deadline
    # Synthetic unit geometry only: stand in for an independently qualified
    # wider cell; real cache receipt/context checks have separate integration.
    guard.certificate=replace(guard.certificate,radii=guard.certificate.radii+.1)
    rt.body.replace("left",target,deadline,now)
    end,wend,decision=rt._next_guarded(now+2_000_000)
    assert decision.accepted and rt.body.mode("left")=="pursuit"
    assert rt.body.deadline("left")==deadline
    rt.body.adopt(now+2_000_000);rt.wheels.adopt(now+2_000_000)
    assert rt.body.state is end
