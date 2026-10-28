"""Immutable original analytic brake programme and its qualified full envelope.

Continuing a committed programme does NOT restart acceleration cancellation.
Every current/next sample must match the bound programme and exact elapsed time.
"""
from dataclasses import dataclass
from types import SimpleNamespace
import math
import numpy as np
from .qualified_region import GROUPS,GuardContext,immutable,digest
from .motion import JointState,BrakeTrajectory
from .stopping_reserve import stopping_set,StoppingSet

def _state(s):return JointState(*(immutable(getattr(s,k))for k in('position','velocity','acceleration')))
@dataclass(frozen=True,init=False,eq=False)
class CommittedBrake:
 @classmethod
 def from_state(cls,group,initial,profile,context):
  if type(context)is not GuardContext or type(initial)is not JointState:raise ValueError('typed_committed_brake_origin')
  wheel=group=='wheels'
  if wheel:
   if len(profile.names)!=3:raise ValueError('wheel_brake_profile')
   ids=tuple(range(3));subset=profile
  else:
   if group not in GROUPS or len(profile.names)!=20 or profile.identity!=context.limits:raise ValueError('exact_body_brake_profile')
   ids=GROUPS[group];subset=SimpleNamespace(names=tuple(profile.names[i]for i in ids),**{k:immutable(getattr(profile,k)[list(ids)])for k in('reference_velocity','reference_acceleration','reference_jerk','motion_velocity','max_brake_time','max_brake_travel')})
  if initial.position.shape!=(len(ids),):raise ValueError('exact_group_brake_dimension')
  proportional=wheel and profile.brake_policy!='independent_axis_v1'
  if proportional:
   from .wheel_motion import ProportionalWheelBrake,_ScalarProfile
   original=ProportionalWheelBrake(initial,profile);p=original.scalar;scalar=stopping_set(p.initial.position,p.initial.velocity,p.initial.acceleration,_ScalarProfile(profile))
   basis=immutable(original.basis,(3,));u=initial.position+basis*scalar.lower[0];v=initial.position+basis*scalar.upper[0]
   box=StoppingSet(np.minimum(u,v),np.maximum(u,v),np.repeat(scalar.brake_time,3),abs(basis)*scalar.brake_travel[0],abs(basis)*scalar.total_travel[0],abs(basis)*scalar.peak_velocity[0])
  else:
   original=BrakeTrajectory(initial,subset);p=original;basis=None;box=stopping_set(initial.position,initial.velocity,initial.acceleration,subset)
  obj=object.__new__(cls)
  values=dict(group=group,context=context,profile_identity=profile.identity,indices=ids,initial=_state(initial),program_initial=_state(p.initial),phases=tuple(tuple((float(t),float(j))for t,j in axis)for axis in p.phases),durations=immutable(p.durations),duration=float(original.duration),basis=basis,box=StoppingSet(*(immutable(getattr(box,k))for k in('lower','upper','brake_time','brake_travel','total_travel','peak_velocity'))))
  for k,v in values.items():object.__setattr__(obj,k,v)
  object.__setattr__(obj,'program_identity',digest(obj.to_dict()));return obj
 def to_dict(self):
  return dict(schema='committed-analytic-brake-v1',group=self.group,context=self.context.to_dict(),profile_identity=self.profile_identity,indices=list(self.indices),initial={k:getattr(self.initial,k).tolist()for k in('position','velocity','acceleration')},program_initial={k:getattr(self.program_initial,k).tolist()for k in('position','velocity','acceleration')},phases=self.phases,durations=self.durations.tolist(),duration=self.duration,basis=None if self.basis is None else self.basis.tolist(),box={k:getattr(self.box,k).tolist()for k in('lower','upper','brake_time','brake_travel','total_travel','peak_velocity')})
 def _sample_values(self,elapsed):
  if type(elapsed)not in(int,float)or not math.isfinite(elapsed)or elapsed<0:raise ValueError('original_brake_elapsed')
  p,v,a=(getattr(self.program_initial,k).tolist()for k in('position','velocity','acceleration'))
  for i,phases in enumerate(self.phases):
   x,y,z=p[i],v[i],a[i];remaining=max(0.,elapsed)
   for duration,jerk in phases:
    dt=min(remaining,float(duration));jerk=float(jerk);x+=y*dt+z*dt*dt/2+jerk*dt**3/6;y+=z*dt+jerk*dt*dt/2;z+=jerk*dt;remaining-=dt
    if remaining<=0:break
   p[i]=x;v[i]=0. if elapsed>=self.durations[i]else y;a[i]=0. if elapsed>=self.durations[i]else z
  if self.basis is not None:return self.initial.position+self.basis*p[0],self.basis*v[0],self.basis*a[0]
  return p,v,a
 def sample(self,elapsed):
  return JointState.create(*self._sample_values(elapsed))
 def matches_indexed(self,state,elapsed):
  """Compare every original programme scalar against an acquired full state.

  The guard has already validated the complete state. Avoid constructing two
  temporary JointStates for this exact comparison; no decision is cached.
  """
  indices=tuple(range(3))if self.group=='wheels'else GROUPS[self.group]
  if self.indices!=indices:return False
  expected=self._sample_values(elapsed)
  if any(len(values)!=len(indices)for values in expected):return False
  return all(value==observed[index]for observed,values in zip((state.position,state.velocity,state.acceleration),expected)for index,value in zip(indices,values))
 def matches(self,state,elapsed):
  expected=self.sample(elapsed)
  return all(np.array_equal(getattr(expected,k),getattr(state,k))for k in('position','velocity','acceleration'))
