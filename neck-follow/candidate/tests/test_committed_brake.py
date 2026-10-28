from dataclasses import replace
import numpy as np
import pytest
from region_guard_fixture import objects,call
from teleop_v2.motion import JointState,BrakeTrajectory
from teleop_v2.committed_brake import CommittedBrake
from teleop_v2.stopping_reserve import stopping_set

def test_tight_initial_brake_region_survives_entire_original_programme_to_rest():
 p,w,q,ctx,origin,cert,g,s,wheel=objects(reaction=.002);v=np.zeros(20);v[0]=.5;initial=JointState.create(q,v);box=stopping_set(q,v,np.zeros(20),p);centre=(box.lower+box.upper)/2;radius=(box.upper-box.lower)/2+p.tracking_error+2e-10;cert=replace(cert,centres=centre[None,:],radii=radius[None,:]);g=type(g)(cert,p,w,expected_context=ctx)
 binding=CommittedBrake.from_state('left',JointState.create(q[:7],v[:7]),p,ctx)
 for tick in range(int(np.ceil(binding.duration/.002))+2):
  t=tick*.002;a=binding.sample(t);b=binding.sample(t+.002);current=JointState.create(np.r_[a.position,q[7:]],np.r_[a.velocity,np.zeros(13)],np.r_[a.acceleration,np.zeros(13)]);after=JointState.create(np.r_[b.position,q[7:]],np.r_[b.velocity,np.zeros(13)],np.r_[b.acceleration,np.zeros(13)]);pos=origin.copy();pos[list(cert.qpos_ids)]=current.position
  d=call(g,current,wheel,pos,ctx,next_reference=after,mode='brake',executing_brakes={'left':(binding,t)});assert d.accepted and d.brake_valid,(tick,d)
 assert np.all(binding.sample(binding.duration+.002).velocity==0)

@pytest.mark.parametrize('group',['left','right','head','torso','steering'])
def test_binding_samples_match_original_group_brake_exactly(group):
 from types import SimpleNamespace
 from teleop_v2.qualified_region import GROUPS
 p,w,q,ctx,*_=objects();ids=list(GROUPS[group]);v=np.full(len(ids),.01);a=np.zeros(len(ids));s=JointState.create(q[ids],v,a);subset=SimpleNamespace(names=tuple(p.names[i]for i in ids),**{k:getattr(p,k)[ids]for k in('reference_acceleration','reference_jerk','motion_velocity','max_brake_time','max_brake_travel')});original=BrakeTrajectory(s,subset);b=CommittedBrake.from_state(group,s,p,ctx)
 assert tuple(original.phases)==b.phases
 for t in np.linspace(0,original.duration+.002,31):assert b.matches(original.sample(float(t)),float(t))

def test_proportional_wheel_programme_and_box_are_preserved():
 from teleop_v2.wheel_motion import ProportionalWheelBrake
 p,w,q,ctx,*_=objects();s=JointState.create([0,0,0],[.4,-.2,.1],[.08,-.04,.02]);original=ProportionalWheelBrake(s,w);b=CommittedBrake.from_state('wheels',s,w,ctx)
 assert np.array_equal(b.basis,original.basis)and b.phases==tuple(original.scalar.phases)
 for t in np.linspace(0,original.duration+.002,51):
  assert b.matches(original.sample(float(t)),float(t));assert np.all(original.sample(float(t)).position>=b.box.lower)and np.all(original.sample(float(t)).position<=b.box.upper)

def test_wrong_programme_elapsed_or_context_cannot_claim_brake():
 p,w,q,ctx,origin,cert,g,s,wheel=objects();v=np.zeros(7);v[0]=.3;b=CommittedBrake.from_state('left',JointState.create(q[:7],v),p,ctx);s=JointState.create(q,np.r_[v,np.zeros(13)])
 d=call(g,s,wheel,origin,ctx,mode='brake',executing_brakes={'left':(b,.002)});assert not d.accepted and not d.brake_valid
 with pytest.raises(Exception):b.program_identity='0'*64
