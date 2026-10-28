"""R05/R16-R18: exact mixed committed programmes retain fresh guard checks."""
from dataclasses import replace
import numpy as np
import pytest
from region_guard_fixture import objects,call
from teleop_v2.motion import JointState
from teleop_v2.committed_brake import CommittedBrake
from teleop_v2.qualified_region import GROUPS

@pytest.mark.parametrize('group', [*GROUPS,'wheels'])
def test_indexed_progression_matches_original_samples_for_every_axis_group(group):
 p,w,q,ctx,*_=objects();ids=list(range(3))if group=='wheels'else list(GROUPS[group]);profile=w if group=='wheels'else p
 initial=JointState.create(np.zeros(3)if group=='wheels'else q[ids],np.full(len(ids),.01),np.full(len(ids),.001))
 b=CommittedBrake.from_state(group,initial,profile,ctx)
 for t in np.linspace(0.,b.duration+.004,41):
  t=float(t);own=b.sample(t);values=[np.zeros(3 if group=='wheels'else 20)for _ in range(3)]
  for field,value in zip(('position','velocity','acceleration'),values):value[ids]=getattr(own,field)
  source=JointState.create(*values);assert b.matches_indexed(source,t)
  for field in ('position','velocity','acceleration'):
   changed=[getattr(source,k).copy()for k in ('position','velocity','acceleration')];value=changed[('position','velocity','acceleration').index(field)]
   value[ids[0]]=np.nextafter(value[ids[0]],np.inf)
   assert not b.matches_indexed(JointState.create(*changed),t)


def mixed(t=0.,ordinary=True):
 p,w,q,ctx,origin,cert,g,s,wheel=objects(reaction=.002)
 b=CommittedBrake.from_state('left',JointState.create(q[:7],np.r_[.3,np.zeros(6)]),p,ctx)
 states=[]
 for elapsed in(t,t+.002):
  part=b.sample(elapsed);pos=q.copy();vel=np.zeros(20);acc=np.zeros(20)
  pos[:7]=part.position;vel[:7]=part.velocity;acc[:7]=part.acceleration
  if ordinary:pos[7]+=.1*elapsed;vel[7]=.1;pos[14]+=.01*elapsed;vel[14]=.01
  states.append(JointState.create(pos,vel,acc))
 origin=origin.copy();origin[list(cert.qpos_ids)]=states[0].position
 return g,states,wheel,origin,ctx,b

@pytest.mark.parametrize('ordinary',[True,False])
def test_mixed_and_all_brake_progression_is_rechecked_across_changing_peer_axes(ordinary):
 for t in np.arange(0.,.08,.002):
  g,(s,n),wheel,origin,ctx,b=mixed(float(t),ordinary)
  groups=('right','head')if ordinary else()
  d=call(g,s,wheel,origin,ctx,next_reference=n,ordinary_groups=groups,mode='ordinary'if ordinary else'brake',executing_brakes={'left':(b,float(t))})
  assert d.accepted and d.brake_valid
  if ordinary:
   expired=call(g,s,wheel,origin,ctx,next_reference=n,ordinary_groups=groups,authority_valid=False,executing_brakes={'left':(b,float(t))})
   assert not expired.accepted and expired.brake_valid and expired.reason=='ordinary_authority_expired'

@pytest.mark.parametrize('field',['position','velocity','acceleration'])
def test_next_programme_one_ulp_change_cannot_reuse_success(field):
 g,(s,n),wheel,origin,ctx,b=mixed(.01);args=dict(next_reference=n,ordinary_groups=('right','head'),executing_brakes={'left':(b,.01)})
 assert call(g,s,wheel,origin,ctx,**args).accepted
 values=[getattr(n,k).copy()for k in ('position','velocity','acceleration')];x=values[('position','velocity','acceleration').index(field)];x[0]=np.nextafter(x[0],np.inf)
 args['next_reference']=JointState.create(*values);d=call(g,s,wheel,origin,ctx,**args)
 assert not d.accepted and d.brake_valid and d.reason=='malformed_or_unbounded_guard_state'

@pytest.mark.parametrize('kind',['elapsed','programme','context','measurement','torn'])
def test_mixed_success_cannot_cache_current_programme_or_measurement_authority(kind):
 g,(s,n),wheel,origin,ctx,b=mixed(.01);args=dict(next_reference=n,ordinary_groups=('right','head'),executing_brakes={'left':(b,.01)})
 assert call(g,s,wheel,origin,ctx,**args).accepted
 if kind=='elapsed':args['executing_brakes']={'left':(b,.012)}
 elif kind=='programme':
  p=g.profile;initial=JointState.create(b.initial.position+1e-8,b.initial.velocity,b.initial.acceleration);args['executing_brakes']={'left':(CommittedBrake.from_state('left',initial,p,ctx),.01)}
 elif kind=='context':ctx=replace(ctx,scene='0'*64)
 elif kind=='measurement':args['measurement_ns']=749999999
 else:origin=origin.copy();origin[g.certificate.qpos_ids[0]]+=1e-9
 d=call(g,s,wheel,origin,ctx,**args);assert not d.accepted and not d.brake_valid


def test_scoped_mixed_ordinary_stop_refusal_retains_original_brake():
 g,(s,n),wheel,origin,ctx,b=mixed(.01)
 # A delayed ordinary stop may exhaust a tight right-axis cell while the
 # separately checked original left brake plus immediate right stop fits.
 stop,_=g._stop(s,(),{'left':(b,.01)});future,_=g._stop(n,('right','head'),{'left':(b,.01)})
 ordinary,_=g._stop(s,('right','head'),{'left':(b,.01)})
 lower=np.minimum(stop.lower,np.minimum(ordinary.lower,future.lower));upper=np.maximum(stop.upper,np.maximum(ordinary.upper,future.upper))
 centre=(lower+upper)/2;radius=(upper-lower)/2+g.profile.tracking_error+1e-8
 radius[7]=(stop.upper[7]-stop.lower[7])/2+g.profile.tracking_error[7]+1e-8;centre[7]=(stop.upper[7]+stop.lower[7])/2
 cert=replace(g.certificate,centres=centre[None,:],radii=radius[None,:],qualification={**g.certificate.qualification,'method':'native-full-cartesian-cells-v1'});guard=type(g)(cert,g.profile,g.wheel_limits,expected_context=ctx)
 d=call(guard,s,wheel,origin,ctx,next_reference=n,ordinary_groups=('right','head'),executing_brakes={'left':(b,.01)})
 assert not d.accepted and d.brake_valid and d.reason=='next_coupled_geometry_region'and d.affected_groups==('right',)

@pytest.mark.parametrize('kind',['wrong_indices','short_indices','empty_programme'])
def test_mutated_programme_cannot_truncate_indexed_progression(kind):
 g,(s,n),wheel,origin,ctx,b=mixed(.01)
 if kind=='wrong_indices':object.__setattr__(b,'indices',tuple(range(7,14)))
 elif kind=='short_indices':object.__setattr__(b,'indices',b.indices[:-1])
 else:
  object.__setattr__(b,'program_initial',JointState.create([]));object.__setattr__(b,'phases',())
 assert not b.matches_indexed(s,.01)
 d=call(g,s,wheel,origin,ctx,next_reference=n,ordinary_groups=('right','head'),executing_brakes={'left':(b,.01)})
 assert not d.accepted and not d.brake_valid

@pytest.mark.parametrize('field',['position','velocity','acceleration'])
def test_malformed_canonical_shape_cannot_alias_a_valid_committed_stop_cache(field):
 from types import SimpleNamespace
 g,(s,n),wheel,origin,ctx,b=mixed(.01);g._stop(s,(),{'left':(b,.01)})
 values={k:getattr(s,k)for k in('position','velocity','acceleration')};values[field]=values[field].reshape(20,1)
 with pytest.raises(ValueError):g._stop(SimpleNamespace(**values),(),{'left':(b,.01)})
