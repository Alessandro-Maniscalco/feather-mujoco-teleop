import numpy as np
import pytest
from teleop_v2.stopping_reserve import stopping_set,transition_valid
from teleop_v2.motion import JointState,BrakeTrajectory,MotionGenerator
from region_guard_fixture import objects

def test_signed_enclosure_contains_exact_original_brake_extrema_200states():
 p,*_=objects();rng=np.random.default_rng(91024);q=(p.lower+p.upper)/2
 for _ in range(200):
  v=rng.uniform(-.2,.2,20)*p.reference_velocity;a=rng.uniform(-.25,.25,20)*p.reference_acceleration;s=JointState.create(q,v,a);b=BrakeTrajectory(s,p).export();lo,hi,*_=b.extrema();box=stopping_set(q,v,a,p)
  assert np.all(lo>=box.lower-1e-12)and np.all(hi<=box.upper+1e-12)
  assert np.all(b.duration<=box.brake_time.max()+1e-12)

def test_finite_reaction_and_jerk_cancel_cannot_use_instant_deceleration():
 p,*_=objects();q=(p.lower+p.upper)/2;v=p.reference_velocity*.35;a=p.reference_acceleration*.2
 zero=stopping_set(q,v,a,p);delayed=stopping_set(q,v,a,p,reaction_s=.065)
 assert np.all(delayed.upper>=zero.upper)and np.all(delayed.lower<=zero.lower)
 assert np.all(delayed.brake_time>0)and np.all(delayed.peak_velocity>=v)
 assert np.any(zero.brake_travel>v*v/(2*p.reference_acceleration))

def test_reaction_interval_contains_qualified_generator_prefix_and_its_brake():
 p,*_=objects();q=(p.lower+p.upper)/2;rng=np.random.default_rng(42);generator=MotionGenerator(p)
 for _ in range(30):
  state=JointState.create(q);target=q+rng.uniform(-.05,.05,20)*(p.upper-p.lower);path=generator.propose(state,target).export();t=min(.065,path.duration);box=stopping_set(q,state.velocity,state.acceleration,p,reaction_s=t);at=path.sample(t);brake=BrakeTrajectory(at,p).export();lo,hi,*_=path.extrema(0,t);bl,bh,*_=brake.extrema()
  assert np.all(np.minimum(lo,bl)>=box.lower-1e-11)and np.all(np.maximum(hi,bh)<=box.upper+1e-11)

@pytest.mark.parametrize('bad',[float('nan'),float('inf'),-.001,.06500001,True])
def test_bad_reaction_rejected(bad):
 p,_,q,*_=objects()
 with pytest.raises(ValueError):stopping_set(q,np.zeros(20),np.zeros(20),p,reaction_s=bad)

def test_wrong_dimension_nonfinite_and_no_brake_reserve_rejected():
 p,_,q,*_=objects()
 for value in [np.zeros(19),np.full(20,np.nan)]:
  with pytest.raises(ValueError):stopping_set(q,value,np.zeros(20),p)
 with pytest.raises(ValueError):stopping_set(q,np.zeros(20),p.reference_acceleration*2,p)

def test_next_step_cannot_teleport_or_skip_jerk():
 p,_,q,*_=objects();s=JointState.create(q);assert transition_valid(s,s,p)
 assert not transition_valid(s,JointState.create(q+.001),p)
 assert not transition_valid(s,JointState.create(q,np.zeros(20),p.reference_jerk*.003),p)
 assert not transition_valid(s,s,p,.004)


def test_bounded_scalar_brake_kernel_matches_independent_original_interval_algebra():
 from teleop_v2.stopping_reserve import brake_box
 from teleop_v2.brake_enclosure import brake_box as original
 rng=np.random.default_rng(816)
 for _ in range(500):
  A=rng.uniform(.2,4.,20);J=rng.uniform(10.,160.,20);v=np.sort(rng.uniform(-.7,.7,(2,20)),axis=0);a=np.sort(rng.uniform(-1.,1.,(2,20))*A,axis=0)
  actual=brake_box(*v,*a,A,J);expected=original(*v,*a,A,J)
  for x,y in zip(actual,expected):np.testing.assert_allclose(x,y,rtol=2e-14,atol=2e-14)


def test_zero_reaction_keeps_original_tolerated_acceleration_without_interval_inversion():
 from region_guard_fixture import objects
 p,*_=objects();q=(p.lower+p.upper)/2;a=p.reference_acceleration.copy();a[0]+=1e-14
 z=stopping_set(q,np.zeros(20),a,p,reaction_s=0.);assert np.isfinite(z.lower).all()
 a[0]+=2e-10
 with pytest.raises(ValueError):stopping_set(q,np.zeros(20),a,p,reaction_s=0.)
