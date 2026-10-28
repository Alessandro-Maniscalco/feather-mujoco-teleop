from dataclasses import replace
import numpy as np
import pytest
from region_guard_fixture import objects,call
from teleop_v2.motion import JointState,BrakeTrajectory
from teleop_v2.stopping_reserve import stopping_set


def test_ordinary_refusal_retains_separate_valid_brake_and_expiry_does_not_renew():
 p,w,q,ctx,origin,cert,guard,s,wheel=objects();d=call(guard,s,wheel,origin,ctx,authority_valid=False)
 assert not d.accepted and d.brake_valid and d.reason=='ordinary_authority_expired'
 assert call(guard,s,wheel,origin,ctx,authority_valid=False,mode='brake').accepted
 d=call(guard,s,wheel,origin,ctx,next_reference=JointState.create(q+.001));assert not d.accepted and d.brake_valid

@pytest.mark.parametrize('field',['model','configuration','limits','geometry','scene','tool_payload','coupling'])
def test_invalidation_cannot_inherit_unproved_braking(field):
 p,w,q,ctx,origin,cert,guard,s,wheel=objects();d=call(guard,s,wheel,origin,replace(ctx,**{field:'0'*64}));assert not d.accepted and not d.brake_valid and d.reason=='context_invalidated'

@pytest.mark.parametrize('kind',['stale','future','NaN','torn','height','tilt'])
def test_acquisition_and_root_boundary_failures(kind):
 p,w,q,ctx,origin,cert,guard,s,wheel=objects();kwargs={};x=origin.copy()
 if kind=='stale':kwargs['measurement_ns']=749999999
 elif kind=='future':kwargs['measurement_ns']=1000000001
 elif kind=='NaN':
  from types import SimpleNamespace
  kwargs['measured']=SimpleNamespace(position=q*float('nan'),velocity=np.zeros(20),acceleration=np.zeros(20))
 elif kind=='torn':x[cert.qpos_ids[0]]+=1e-9
 elif kind=='height':x[2]+=.000200001
 else:x[3:7]=[np.cos(.000601/2),np.sin(.000601/2),0,0]
 d=call(guard,s,wheel,x,ctx,**kwargs);assert not d.accepted and not d.brake_valid

def test_flat_floor_planar_translation_and_yaw_preserve_certificate():
 p,w,q,ctx,origin,cert,guard,s,wheel=objects();x=origin.copy();x[:2]=[.62,-.4];angle=.5;x[3:7]=[np.cos(angle/2),0,0,np.sin(angle/2)];assert call(guard,s,wheel,x,ctx).accepted

def test_local_joint_exhaustion_only_fences_affected_arm():
 p,w,q,ctx,origin,cert,guard,s,wheel=objects();q=q.copy();q[0]=p.upper[0]-.0001;s=JointState.create(q);origin=origin.copy();origin[list(cert.qpos_ids)]=q;d=call(guard,s,wheel,origin,ctx)
 assert not d.accepted and not d.brake_valid and d.affected_groups==('left',)

def test_coupled_all_pair_stop_set_rejects_independent_axis_false_accept():
 p,w,q,ctx,origin,cert,guard,s,wheel=objects(reaction=0.);dt=.002;j=p.reference_jerk[0];v=np.zeros(20);a=np.zeros(20);dq=np.zeros(20);v[[0,7]]=.5*j*dt*dt;a[[0,7]]=j*dt;dq[[0,7]]=j*dt**3/6;next_s=JointState.create(q+dq,v,a);box=stopping_set(next_s.position,v,a,p);single=max(abs(box.lower[0]-q[0]),abs(box.upper[0]-q[0]));L=np.zeros((1,20));L[0,[0,7]]=1
 margin=2*p.tracking_error[0]+1.5*single
 p,w,q,ctx,origin,cert,guard,s,wheel=objects(reaction=0.,levers=L,margins=[[margin]])
 both=call(guard,s,wheel,origin,ctx,next_reference=next_s);assert not both.accepted and both.brake_valid and both.affected_groups==('left','right')
 for index in (0,7):
  pp=q.copy();vv=np.zeros(20);aa=np.zeros(20);pp[index]+=dq[index];vv[index]=v[index];aa[index]=a[index]
  assert call(guard,s,wheel,origin,ctx,next_reference=JointState.create(pp,vv,aa)).accepted

def test_wheel_limits_are_independent_and_reaction_policy_cannot_shrink():
 p,w,q,ctx,origin,cert,guard,s,wheel=objects();bad=JointState.create(np.zeros(3),np.full(3,w.velocity_rad_s+1),np.zeros(3));d=call(guard,s,wheel,origin,ctx,measured_wheels=bad);assert not d.accepted and d.affected_groups==('wheels',)


def test_moving_current_assessment_is_not_a_fake_next_transition():
 p,w,q,ctx,origin,cert,g,s,wheel=objects(reaction=.002);v=np.zeros(20);v[0]=.2;s=JointState.create(q,v)
 d=g.assess_current(s,s,wheel_reference=wheel,measured_wheels=wheel,origin_qpos=origin,now_ns=10,measurement_ns=10,context=ctx)
 assert d.accepted and d.brake_valid and d.reason=='current_brake_valid'
 d=call(g,s,wheel,origin,ctx,mode='brake');assert not d.accepted and d.brake_valid and d.reason=='next_reference_not_jerk_continuous'

def test_mixed_braking_peer_above_ordinary_speed_keeps_healthy_arm():
 p,w,q,ctx,origin,cert,g,s,wheel=objects(reaction=.002);v=np.zeros(20);v[14]=p.reference_velocity[14]+.001;a=np.zeros(20);a[14]=-.2
 s=JointState.create(q,v,a);b=BrakeTrajectory(s,p).sample(.002)
 d=call(g,s,wheel,origin,ctx,next_reference=b,ordinary_groups=('left',))
 assert d.accepted and d.brake_valid
 d=call(g,s,wheel,origin,ctx,next_reference=b);assert not d.accepted and d.brake_valid and d.reason=='ordinary_stopping_reserve_unavailable'

def test_ordinary_delayed_reserve_can_fail_with_valid_immediate_brake():
 p,w,q,ctx,origin,cert,g,s,wheel=objects(reaction=.065);q=q.copy();q[0]=p.upper[0]-p.tracking_error[0]-.001;origin=origin.copy();origin[list(cert.qpos_ids)]=q;s=JointState.create(q)
 d=call(g,s,wheel,origin,ctx);assert not d.accepted and d.brake_valid and d.reason=='ordinary_stopping_reserve_exhausted'

@pytest.mark.parametrize('groups',[('foreign',),('left','left'),{'left':True}])
def test_malformed_group_phases_are_rejected(groups):
 p,w,q,ctx,origin,cert,g,s,wheel=objects();d=call(g,s,wheel,origin,ctx,ordinary_groups=groups);assert not d.accepted

def test_bad_proposed_state_does_not_erase_established_fallback():
 p,w,q,ctx,origin,cert,g,s,wheel=objects();d=call(g,s,wheel,origin,ctx,next_reference=object());assert not d.accepted and d.brake_valid

def test_direct_certified_cell_boundary_is_not_nearest_sample_approval():
 p,w,q,ctx,origin,cert,g,s,wheel=objects(reaction=0.);radii=np.full((1,20),.01);cert=replace(cert,radii=radii);g=type(g)(cert,p,w,expected_context=ctx)
 q=q.copy();q[0]+=.011;origin=origin.copy();origin[list(cert.qpos_ids)]=q;s=JointState.create(q);d=call(g,s,wheel,origin,ctx);assert not d.accepted and not d.brake_valid


def test_exact_next_to_current_cache_is_bound_to_state_and_group_phase():
 p,w,q,ctx,origin,cert,g,s,wheel=objects(reaction=.002);v=np.zeros(20);v[0]=.1;s=JointState.create(q,v);n=JointState.create(q+v*.002,v)
 assert call(g,s,wheel,origin,ctx,next_reference=n).accepted
 assert len(g._stop_cache)<=16
 a,b=g._stop(n,());c,d=g._stop(n,());assert a is c
 x=JointState.create(n.position+1e-8,n.velocity,n.acceleration);e,f=g._stop(x,());assert e is not a
 z,_=g._stop(n,('left',));assert z is not a
