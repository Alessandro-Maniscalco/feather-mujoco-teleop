"""Cheap coupled reference-region guard; no source, process or actuator authority.

Assess current brake validity independently of a proposed ordinary next state.
Context invalidation/exhaustion never converts an unsafe brake into approval.
Existing acquired-measurement/effort/root guards remain mandatory each2ms.
"""
from dataclasses import dataclass
import math
import numpy as np
from .qualified_region import RegionCertificate,GuardContext,GROUPS
from .stopping_reserve import StoppingSet,stopping_set,vector,transition_valid

@dataclass(frozen=True)
class GuardDecision:
 accepted:bool
 reason:str
 brake_valid:bool
 affected_groups:tuple
 cell_id:int|None
 minimum_margin_m:float
 scope:str='Conditional full20-axis independent-stop reference geometry plus declared tracking; measured dynamics remain separate.'

class RegionGuard:
 def __init__(self,certificate,profile,wheel_limits,*,expected_context,reaction_s=None,max_cell_checks=8,stopping_kernel=None,expected_stopping_kernel_identity=None,region_cache=None,numeric_guard=None):
  if certificate.context!=expected_context:raise ValueError('independent_region_context_required')
  if certificate.qualification.get('wheel_limits_identity')!=wheel_limits.identity:raise ValueError('exact_region_wheel_limits')
  if type(certificate)is not RegionCertificate or certificate.context.limits!=profile.identity or not np.array_equal(certificate.tracking_error,profile.tracking_error):raise ValueError('exact_region_profile')
  if reaction_s is None:reaction_s=certificate.qualification.get('reaction_s')
  if reaction_s!=certificate.qualification.get('reaction_s'):raise ValueError('exact_certificate_reaction_policy')
  if type(reaction_s)not in(int,float)or not math.isfinite(reaction_s)or not 0<=reaction_s<=.065:raise ValueError('bounded_reaction')
  if type(max_cell_checks)is not int or not 1<=max_cell_checks<=32:raise ValueError('bounded_cell_search')
  self._numeric_checks=None
  if numeric_guard is not None:
   from .body_numeric_guard import NumericGuard
   if type(numeric_guard)is not NumericGuard:raise ValueError('selected_owned_numeric_guard_required')
   self._numeric_checks=numeric_guard.region_checks(profile,wheel_limits)
  self.region_cache=region_cache
  if region_cache is not None:
   from .region_cache import RegionCache
   if type(region_cache)is not RegionCache or region_cache.context!=expected_context or region_cache.pair_identity!=certificate.pair_identity:raise ValueError('exact_region_cache_context')
  self._stopping_kernel=stopping_kernel
  self.stopping_kernel_identity=None
  if stopping_kernel is not None:
   from .native_stopping_reserve import NativeStoppingKernel
   if type(stopping_kernel)is not NativeStoppingKernel or expected_stopping_kernel_identity!=stopping_kernel.identity:raise ValueError('independent_stopping_kernel_identity_required')
   stopping_kernel.bind(profile);stopping_kernel.bind(wheel_limits);self.stopping_kernel_identity=stopping_kernel.identity
  elif expected_stopping_kernel_identity is not None:raise ValueError('missing_selected_stopping_kernel')
  self._reserve=stopping_set if stopping_kernel is None else stopping_kernel.stopping_set
  self._profile_identity=profile.identity;self._wheel_identity=wheel_limits.identity
  self.certificate=certificate;self.profile=profile;self.wheel_limits=wheel_limits;self.reaction_s=float(reaction_s);self.max_cell_checks=max_cell_checks;self.last_cell=0;self._stop_cache={};self._wheel_stop_cache={};self._committed_stop_cache={};self._identity=certificate.identity;self._native_cells=certificate.qualification.get('method')=='native-full-cartesian-cells-v1'
  if self._native_cells and(certificate.levers.shape!=(1,20)or np.any(certificate.levers!=0)or np.any(certificate.margins<0)):raise ValueError('exact_native_full_cell_proof_shape')
 @property
 def identity(self):return self._identity
 @property
 def origin_qpos(self):return self.certificate.origin_qpos
 @property
 def context(self):return self.certificate.context
 def runtime_artifact_paths(self):
  if self._stopping_kernel is None:return ()
  from pathlib import Path
  from . import native_stopping_reserve
  k=self._stopping_kernel
  return tuple(str(x)for x in(Path(native_stopping_reserve.__file__),Path(native_stopping_reserve.__file__).with_name('stopping_reserve_kernel.c'),Path(k.path),Path(k.path).parent/'BUILD.json'))
 @classmethod
 def from_dict(cls,value,expected_context,expected_sha256,profile,wheel_limits,**kwargs):
  return cls(RegionCertificate.from_dict(value,expected_context,expected_sha256),profile,wheel_limits,expected_context=expected_context,**kwargs)
 def _groups(self,indices):return tuple(n for n,ids in GROUPS.items()if any(i in indices for i in ids))
 def _cells(self,q):
  if len(self.certificate.centres)==1:return(0,)
  # Bounded geometric searches: nearest anchors are candidates only; no nearest
  # point or sampled coverage is accepted without ALL pair inequalities.
  d=np.max(abs(self.certificate.centres-q),axis=1);order=np.argsort(d,kind='stable')[:self.max_cell_checks]
  return tuple(dict.fromkeys([self.last_cell,*map(int,order)]))[:self.max_cell_checks]
 def _contains(self,low,high,cells,*,pin=True):
  best=-math.inf;pair=None;self._violating_axes=()
  if self.region_cache is not None:
   hit=self.region_cache.contains(low,high,self.certificate.tracking_error,pin=pin)
   if hit is not None:return True,hit[0],hit[1],None
   best,self._violating_axes=self.region_cache.closest_refusal
  if self._native_cells:
   for cell in cells:
    if self._numeric_checks is None:
     radius=np.maximum(abs(low-self.certificate.centres[cell]),abs(high-self.certificate.centres[cell]))+self.certificate.tracking_error
     slack=self.certificate.radii[cell]-radius;score=float(np.min(slack/self.certificate.radii[cell]));violating=tuple(map(int,np.flatnonzero(slack<0)))
    else:score,violating=self._numeric_checks.native_cell(self.certificate.centres[cell],self.certificate.radii[cell],low,high)
    if score>best:best=score;self._violating_axes=violating
    if not violating and self.certificate.margins[cell,0]>=0:
     if pin:self.last_cell=cell
     self._violating_axes=();return True,cell,float(self.certificate.margins[cell,0]),None
   return False,None,-math.inf,None
  for cell in cells:
   margins=self.certificate.margin(cell,low,high);minimum=float(np.min(margins))
   if minimum>best:best=minimum;pair=int(np.argmin(margins))
   if minimum>=0:
    if pin:self.last_cell=cell
    return True,cell,minimum,None
  return False,None,best,pair
 def _stopping_bad(self,s):
  if self._numeric_checks is not None:return self._numeric_checks.stopping_bad(s)
  p=self.profile
  return np.flatnonzero((s.lower-p.tracking_error<p.lower)|(s.upper+p.tracking_error>p.upper)|(s.brake_time>p.max_brake_time)|(s.brake_travel>p.max_brake_travel)|(s.peak_velocity>p.motion_velocity+1e-10))
 def _wheel_bad(self,s):
  if self._numeric_checks is not None:return bool(self._numeric_checks.stopping_bad(s,wheel=True).size)
  w=self.wheel_limits
  return bool(np.any(s.brake_time>w.max_brake_time)or np.any(s.brake_travel>w.max_brake_travel)or np.any(s.peak_velocity>w.motion_velocity))
 def _stop(self,state,groups,executing_brakes=None):
  if executing_brakes:return self._committed_stop(state,groups,executing_brakes)
  p=self.profile
  key=(np.asarray(state.position,dtype=float).tobytes(),np.asarray(state.velocity,dtype=float).tobytes(),np.asarray(state.acceleration,dtype=float).tobytes(),tuple(groups))
  if key in self._stop_cache:return self._stop_cache[key]
  mask=np.zeros(20,dtype=bool)
  for name in groups:
   if name in GROUPS:mask[list(GROUPS[name])]=True
  s=self._reserve(state.position,state.velocity,state.acceleration,p,reaction_s=self.reaction_s,ordinary_mask=mask)
  bad=self._stopping_bad(s)
  self._stop_cache[key]=(s,bad)
  if groups:
   immediate=StoppingSet(*s.immediate_bounds);ibad=self._stopping_bad(immediate);self._stop_cache[(*key[:3],())]=(immediate,ibad)
  while len(self._stop_cache)>16:self._stop_cache.pop(next(iter(self._stop_cache)))
  return s,bad
 def _committed_stop(self,state,groups,bindings):
  from .motion import JointState
  active={g:item for g,item in bindings.items()if g in GROUPS and g not in groups}
  if not active:return self._stop(state,groups)
  q=np.array(state.position,copy=True);v=np.array(state.velocity,copy=True);a=np.array(state.acceleration,copy=True)
  if any(x.shape!=(20,)for x in(q,v,a)):raise ValueError('exact_committed_body_dimension')
  # These axes are replaced by their ORIGINAL full programme envelope below.
  # Canonicalize only discarded inputs, so progression cannot rebuild the same
  # envelope. Every current/next sample is independently validated each call.
  for name,(binding,elapsed)in active.items():
   ids=list(GROUPS[name]);q[ids]=binding.initial.position;v[ids]=0.;a[ids]=0.
  cache_key=(q.tobytes(),v.tobytes(),a.tobytes(),tuple(groups),tuple((name,item[0].program_identity)for name,item in active.items()))
  if cache_key in self._committed_stop_cache:return self._committed_stop_cache[cache_key]
  base,_=self._stop(JointState(q,v,a),groups)
  fields=[np.array(getattr(base,k),copy=True)for k in('lower','upper','brake_time','brake_travel','total_travel','peak_velocity')]
  for name,(binding,elapsed)in active.items():
   ids=list(GROUPS[name])
   for values,field_name in zip(fields,('lower','upper','brake_time','brake_travel','total_travel','peak_velocity')):values[ids]=getattr(binding.box,field_name)
  result=StoppingSet(*fields);p=self.profile
  bad=self._stopping_bad(result)
  self._committed_stop_cache[cache_key]=(result,bad)
  while len(self._committed_stop_cache)>16:self._committed_stop_cache.pop(next(iter(self._committed_stop_cache)))
  return result,bad
 def _wheel_stop(self,q,v,a,reaction_s,*,ordinary=False):
  # Bounds only: measured state, context, transition and authority are still
  # checked on EVERY call. Exact bytes distinguish velocity/acceleration/mode.
  key=(self._wheel_identity,ordinary,float(reaction_s),*(np.asarray(x,dtype=float).tobytes()for x in(q,v,a)))
  if key not in self._wheel_stop_cache:
   result=self._reserve(q,v,a,self.wheel_limits,reaction_s=reaction_s)
   for field in ('lower','upper','brake_time','brake_travel','total_travel','peak_velocity'):
    getattr(result,field).flags.writeable=False
   self._wheel_stop_cache[key]=result
   while len(self._wheel_stop_cache)>16:self._wheel_stop_cache.pop(next(iter(self._wheel_stop_cache)))
  return self._wheel_stop_cache[key]
 def _validated_brakes(self,bindings,reference,wheel,next_reference,next_wheels,ordinary_groups,current_only,*,current_validated=False):
  if bindings is None or(type(bindings)is dict and not bindings):return {}
  from .committed_brake import CommittedBrake
  if type(bindings)is not dict or any(g not in (*GROUPS,'wheels')for g in bindings):raise ValueError('typed_executing_brakes')
  for group,item in bindings.items():
   if type(item)not in(tuple,list)or len(item)!=2:raise ValueError('original_brake_and_elapsed')
   b,t=item;profile=self.wheel_limits if group=='wheels'else self.profile
   if type(b)is not CommittedBrake or b.group!=group or b.context!=self.context or b.profile_identity!=(self._wheel_identity if group=='wheels'else self._profile_identity):raise ValueError('exact_committed_brake_context')
   source=wheel if group=='wheels'else reference
   if not current_validated and not b.matches_indexed(source,t):raise ValueError('committed_brake_progression_mismatch')
   if not current_only and group not in ordinary_groups:
    source=next_wheels if group=='wheels'else next_reference
    if not b.matches_indexed(source,t+.002):raise ValueError('committed_brake_next_mismatch')
  return bindings
 def _root_valid(self,qpos):
  q=qpos;o=self.certificate.origin_qpos
  if abs(q[3:7]@q[3:7]-1)>1e-8:return False
  def normal(x):
   w,a,b,c=map(float,x[3:7]);return np.array((2*(a*c-w*b),2*(b*c+w*a),1-2*(a*a+b*b)))
  a,b=normal(o),normal(q)
  # Same three scalar products/subtractions as np.cross, without its generic
  # axis/broadcast dispatch. Keep the original norm/dot/atan2 rounding.
  cross=np.array((a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]))
  tilt=math.atan2(float(np.linalg.norm(cross)),float(a@b))
  return bool(abs(q[2]-o[2])<=self.certificate.root_translation_error and tilt<=self.certificate.root_rotation_error)
 def assess_current(self,reference,measured,*,wheel_reference,measured_wheels,origin_qpos,now_ns,measurement_ns,context,executing_brakes=None):
  """Validate acquired state and existing immediate fallback, not a transition."""
  return self._assess(reference,measured,None,wheel_reference=wheel_reference,measured_wheels=measured_wheels,next_wheels=None,origin_qpos=origin_qpos,now_ns=now_ns,measurement_ns=measurement_ns,context=context,mode='brake',ordinary_groups=(),current_only=True,executing_brakes=executing_brakes)
 def assess(self,reference,measured,next_reference,*,wheel_reference,measured_wheels,next_wheels,origin_qpos,now_ns,measurement_ns,context,authority_valid=True,mode='ordinary',ordinary_groups=None,executing_brakes=None):
  return self._assess(reference,measured,next_reference,wheel_reference=wheel_reference,measured_wheels=measured_wheels,next_wheels=next_wheels,origin_qpos=origin_qpos,now_ns=now_ns,measurement_ns=measurement_ns,context=context,authority_valid=authority_valid,mode=mode,ordinary_groups=ordinary_groups,executing_brakes=executing_brakes)
 def _assess(self,reference,measured,next_reference,*,wheel_reference,measured_wheels,next_wheels,origin_qpos,now_ns,measurement_ns,context,authority_valid=True,mode='ordinary',ordinary_groups=None,current_only=False,executing_brakes=None):
  allgroups=tuple(GROUPS)+('wheels',)
  def reject(reason,brake=False,groups=allgroups,cell=None,margin=-math.inf):return GuardDecision(False,reason,brake,tuple(groups),cell,margin)
  if context!=self.certificate.context:return reject('context_invalidated')
  if mode not in('ordinary','brake')or type(authority_valid)is not bool:return reject('explicit_guard_mode_and_authority')
  if ordinary_groups is None:ordinary_groups=allgroups if mode=='ordinary' else ()
  if type(ordinary_groups)not in(tuple,list)or any(type(g)is not str or g not in allgroups for g in ordinary_groups)or len(set(ordinary_groups))!=len(ordinary_groups)or(mode=='brake'and ordinary_groups):return reject('explicit_group_phases')
  ordinary_groups=tuple(ordinary_groups)
  if type(now_ns)is not int or type(measurement_ns)is not int or not 0<=measurement_ns<=now_ns or now_ns-measurement_ns>250000000:return reject('stale_or_future_measurement')
  fallback_valid=False;fallback_cell=None;fallback_margin=-math.inf
  try:
   numeric=None if self._numeric_checks is None else self._numeric_checks.evaluate(reference,measured,wheel_reference,measured_wheels,next_reference,next_wheels)
   if numeric is None:
    q,v,a=(vector(getattr(reference,k),20,k)for k in('position','velocity','acceleration'));actual=[vector(getattr(measured,k),20,'measured_'+k)for k in('position','velocity','acceleration')]
   else:q,v,a=numeric[0][:3];actual=numeric[0][3:6]
   root=vector(origin_qpos,len(self.certificate.origin_qpos),'acquired_qpos')
   if not self._root_valid(root):return reject('root_height_or_tilt_outside_certificate')
   if not np.array_equal(root[list(self.certificate.qpos_ids)],actual[0]):return reject('torn_acquired_position')
   bad=numeric[1]if numeric is not None else np.flatnonzero((abs(actual[0]-q)>self.profile.tracking_error)|(abs(actual[1])>self.profile.motion_velocity)|(abs(actual[2])>self.profile.array('acceleration')))
   if bad.size:return reject('measured_tracking_or_numeric_limit',groups=self._groups(bad))
   if numeric is None:
    wheel=[vector(getattr(wheel_reference,k),3,'wheel_'+k)for k in('position','velocity','acceleration')];mw=[vector(getattr(measured_wheels,k),3,'measured_wheel_'+k)for k in('position','velocity','acceleration')]
   else:wheel=numeric[0][6:9];mw=numeric[0][9:12]
   if (numeric[2]if numeric is not None else np.any(abs(mw[1])>self.wheel_limits.velocity_rad_s)or np.any(abs(mw[2])>self.wheel_limits.acceleration_rad_s2)or np.any(abs(mw[1]-wheel[1])>self.wheel_limits.tracking_velocity_rad_s)):return reject('wheel_measured_limit',groups=('wheels',))
   bindings=self._validated_brakes(executing_brakes,reference,wheel_reference,next_reference,next_wheels,ordinary_groups,True)
   ws=bindings['wheels'][0].box if 'wheels'in bindings else self._wheel_stop(*wheel,0.)
   if self._wheel_bad(ws):return reject('wheel_stopping_exhausted',groups=('wheels',))
   stop,bad=self._stop(reference,(),bindings)
   if bad.size:return reject('current_stopping_reserve_exhausted',groups=self._groups(bad))
   cells=self._cells(q);brake,cell,margin,pair=self._contains(stop.lower,stop.upper,cells)
   if not brake:return reject('current_coupled_brake_region_exhausted',margin=margin)
   fallback_valid=True;fallback_cell=cell;fallback_margin=margin
   if current_only:return GuardDecision(True,'current_brake_valid',True,(),cell,margin)
   self._validated_brakes(bindings,reference,wheel_reference,next_reference,next_wheels,ordinary_groups,False,current_validated=True)
   if ordinary_groups and self.region_cache is not None and self.region_cache.invalidated:return reject('ordinary_region_cache_invalidated',True,cell=cell,margin=margin)
   if ordinary_groups and not authority_valid:return reject('ordinary_authority_expired',True,cell=cell,margin=margin)
   # A stationary Hold's exact next state has the same already-proved stop
   # box and zero jerk transition. Never reuse a measured/authority decision.
   if not ordinary_groups and numeric is not None and numeric[6]:
    return GuardDecision(True,'accepted',True,(),cell,margin)
   if not ordinary_groups and numeric is None and not np.any(v)and not np.any(a)and not np.any(wheel[1])and not np.any(wheel[2]):
    nq,nv,na=(vector(getattr(next_reference,k),20,'next_'+k)for k in('position','velocity','acceleration'))
    if np.array_equal(q,nq)and np.array_equal(v,nv)and np.array_equal(a,na):
     wq,wv,wa=(vector(getattr(next_wheels,k),3,'next_wheel_'+k)for k in('position','velocity','acceleration'))
     if all(np.array_equal(x,y)for x,y in zip(wheel,(wq,wv,wa))):
      return GuardDecision(True,'accepted',True,(),cell,margin)
   try:ordinary_stop,bad=self._stop(reference,ordinary_groups,bindings)
   except ValueError:return reject('ordinary_stopping_reserve_unavailable',True,ordinary_groups,cell,margin)
   if bad.size:return reject('ordinary_stopping_reserve_exhausted',True,self._groups(bad),cell,margin)
   if not(numeric[3]if numeric is not None else transition_valid(reference,next_reference,self.profile)):return reject('next_reference_not_jerk_continuous',True,cell=cell,margin=margin)
   wq,wv,wa=numeric[0][15:18]if numeric is not None else tuple(vector(getattr(next_wheels,k),3,'next_wheel_'+k)for k in('position','velocity','acceleration'))
   W=self.wheel_limits;tol=2e-10
   if (not numeric[4]if numeric is not None else np.any(abs(wa-wheel[2])>W.reference_jerk*.002+tol)or np.any(abs(wv-wheel[1]-wheel[2]*.002)>.5*W.reference_jerk*.002**2+tol)or np.any(abs(wq-wheel[0]-wheel[1]*.002-.5*wheel[2]*.002**2)>W.reference_jerk*.002**3/6+tol)):return reject('next_wheel_not_jerk_continuous',True,('wheels',),cell,margin)
   next_ws=bindings['wheels'][0].box if 'wheels'in bindings and 'wheels'not in ordinary_groups else self._wheel_stop(wq,wv,wa,self.reaction_s if 'wheels'in ordinary_groups else 0.,ordinary='wheels'in ordinary_groups)
   if self._wheel_bad(next_ws):return reject('next_wheel_stopping_outside',True,('wheels',),cell,margin)
   try:after,bad=self._stop(next_reference,ordinary_groups,bindings)
   except ValueError:return reject('next_stopping_reserve_unavailable',True,ordinary_groups,cell,margin)
   ordinary_indices=[i for name in ordinary_groups if name in GROUPS for i in GROUPS[name]]
   if ordinary_indices:bad=np.union1d(bad,[i for i in ordinary_indices if abs(next_reference.velocity[i])>self.profile.reference_velocity[i]+1e-10])
   if bad.size:return reject('next_stopping_reserve_outside',True,self._groups(bad),cell,margin)
   low=np.minimum(ordinary_stop.lower,after.lower);high=np.maximum(ordinary_stop.upper,after.upper);accepted,next_cell,margin,pair=self._contains(low,high,cells,pin=False)
   if not accepted:
    active=np.flatnonzero((abs(v)>1e-12)|(abs(a)>1e-12)|(abs(next_reference.position-q)>1e-12));influence=np.flatnonzero(self.certificate.levers[pair]>0)if pair is not None else np.array(self._violating_axes,dtype=int);groups=self._groups(np.intersect1d(active,influence))or self._groups(influence)or allgroups
    return reject('next_coupled_geometry_region',True,groups,cell,margin)
   return GuardDecision(True,'accepted',True,(),next_cell,margin)
  except(ValueError,TypeError,AttributeError,IndexError,OverflowError):return reject('malformed_or_unbounded_guard_state',fallback_valid,cell=fallback_cell,margin=fallback_margin)

 def extension_request(self,reference,next_reference,request_id,*,ordinary_groups,proactive_span_s=.08,executing_brakes=None):
  """Propose geometric domain only; not an executing trajectory forecast."""
  from .region_cache import RegionRequest
  if type(proactive_span_s)not in(int,float)or not 0<=proactive_span_s<=.15:raise ValueError('bounded_geometric_prefetch_span')
  if any(name not in GROUPS and name!='wheels'for name in ordinary_groups):raise ValueError('typed_group_phases')
  a,bad=self._stop(reference,ordinary_groups,executing_brakes);b,after_bad=self._stop(next_reference,ordinary_groups,executing_brakes)
  if len(bad)or len(after_bad):raise ValueError('no_current_bounded_stop_for_extension')
  low=np.minimum(a.lower,b.lower)-self.profile.tracking_error;high=np.maximum(a.upper,b.upper)+self.profile.tracking_error
  shift=np.asarray(next_reference.velocity)*proactive_span_s+.5*np.asarray(next_reference.acceleration)*proactive_span_s**2;pad=np.r_[np.full(14,.005),.01,.01,.0005,.02,.02,.02]
  desired_low=np.minimum(low,low+shift)-pad;desired_high=np.maximum(high,high+shift)+pad
  if np.any(np.all(np.maximum(abs(desired_low-self.certificate.centres),abs(desired_high-self.certificate.centres))<=self.certificate.radii,axis=1))or(self.region_cache is not None and self.region_cache.covers_domain(desired_low,desired_high)):return None
  return RegionRequest(request_id,self.certificate.context,desired_low,desired_high,low,high)
