"""Bounded geometric region extension. No targets, source leases or authority.

One in-flight request and one replaceable latest request; results are timeless
only under their immutable context. Late/refused work cannot expand permission.
A caller must use an owned worker channel and journal every installed cell.
"""
from dataclasses import dataclass
from collections import OrderedDict
from collections.abc import Mapping
from pathlib import Path
import hashlib,math,time,json
import numpy as np
from .qualified_region import GuardContext,immutable,digest,_freeze,_thaw

def builder_identity(context):
 return digest(dict(schema='region-builder-identity-v1',implementation=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),context=context.to_dict()))

@dataclass(frozen=True)
class RegionRequest:
 request_id:int
 context:GuardContext
 lower:np.ndarray
 upper:np.ndarray
 required_lower:np.ndarray
 required_upper:np.ndarray
 def __post_init__(self):
  if type(self.request_id)is not int or not 0<self.request_id<2**63 or type(self.context)is not GuardContext:raise ValueError('typed_geometry_request')
  for n in('lower','upper','required_lower','required_upper'):object.__setattr__(self,n,immutable(getattr(self,n),(20,)))
  if np.any(self.lower>self.required_lower)or np.any(self.required_lower>self.required_upper)or np.any(self.required_upper>self.upper):raise ValueError('ordered_geometry_request')
 def to_dict(self):return dict(request_id=self.request_id,context=self.context.to_dict(),**{n:getattr(self,n).tolist()for n in('lower','upper','required_lower','required_upper')})
 @classmethod
 def from_dict(cls,v):
  if type(v)is not dict or set(v)!={'request_id','context','lower','upper','required_lower','required_upper'}or len(json.dumps(v,allow_nan=False))>16384:raise ValueError('exact_bounded_region_request')
  return cls(v['request_id'],GuardContext(**v['context']),*[v[n]for n in('lower','upper','required_lower','required_upper')])
 @property
 def identity(self):return digest(self.to_dict())

@dataclass(frozen=True)
class RegionBuildResult:
 request_identity:str
 builder_identity:str
 context:GuardContext
 centre:np.ndarray|None
 radius:np.ndarray|None
 native_witness:object
 reason:str
 build_ns:int
 def __post_init__(self):
  if type(self.context)is not GuardContext or type(self.build_ns)is not int or self.build_ns<0 or any(type(x)is not str or len(x)!=64 or any(c not in'0123456789abcdef'for c in x)for x in(self.request_identity,self.builder_identity))or type(self.reason)is not str:raise ValueError('typed_region_result_binding')
  if (self.centre is None)!=(self.radius is None):raise ValueError('matching_optional_region_box')
  if not isinstance(self.native_witness,Mapping):raise ValueError('typed_native_witness')
  if len(json.dumps(_thaw(self.native_witness),allow_nan=False))>8192:raise ValueError('bounded_native_witness')
  if self.centre is not None:object.__setattr__(self,'centre',immutable(self.centre,(20,)));object.__setattr__(self,'radius',immutable(self.radius,(20,)))
  object.__setattr__(self,'native_witness',_freeze(_thaw(self.native_witness)))
 def to_dict(self):return dict(schema='native-region-addition-v1',request_identity=self.request_identity,builder_identity=self.builder_identity,context=self.context.to_dict(),centre=None if self.centre is None else self.centre.tolist(),radius=None if self.radius is None else self.radius.tolist(),native_witness=_thaw(self.native_witness),reason=self.reason,build_ns=self.build_ns)

 @classmethod
 def from_dict(cls,v):
  if type(v)is not dict or set(v)!={'schema','request_identity','builder_identity','context','centre','radius','native_witness','reason','build_ns'}or v['schema']!='native-region-addition-v1' or len(json.dumps(v,allow_nan=False))>16384:raise ValueError('exact_bounded_region_result')
  return cls(v['request_identity'],v['builder_identity'],GuardContext(**v['context']),v['centre'],v['radius'],v['native_witness'],v['reason'],v['build_ns'])

class RegionBuilder:
 def __init__(self,geometry,profile,origin_qpos,context,*,expected_context,budget_ms=8.):
  from .body_geometry import BodyGeometry
  if type(geometry)is not BodyGeometry or context!=expected_context or context.model!=geometry.model.identity or context.geometry!=geometry.proof_identity or context.limits!=profile.identity:raise ValueError('independent_builder_context')
  if type(budget_ms)not in(int,float)or not math.isfinite(budget_ms)or not 0<budget_ms<=20:raise ValueError('bounded_builder_slice')
  self.geometry=geometry;self.profile=profile;self.origin=geometry._origin(origin_qpos);self.context=context;self.identity=builder_identity(context);self.budget_ns=int(budget_ms*1e6)
 def build(self,request):
  if type(request)is not RegionRequest:raise ValueError('typed_geometry_request_required')
  start=time.monotonic_ns()
  def result(reason,centre=None,radius=None,witness=None):
   witness=witness or {}
   # Native exhausted/minimum-cell refusals report -inf: retain that explicit
   # sentinel as text, not an invalid JSON number or a fabricated clearance.
   # Accepted proof witnesses still require finite numeric margins unchanged.
   if witness.get('accepted') is False and not math.isfinite(witness.get('margin_m',0.)):
    witness=dict(witness,native_margin_nonfinite=repr(witness['margin_m']),margin_m=None)
   return RegionBuildResult(request.identity,self.identity,self.context,centre,radius,witness,reason,time.monotonic_ns()-start)
  if type(request)is not RegionRequest or request.context!=self.context:return result('context_refused')
  # Geometry-domain candidates only; no future trajectory or activation claim.
  witness={}
  for factor,fraction in((1.,.5),(.35,.25),(0.,.25)):
   remaining=start+self.budget_ns-time.monotonic_ns()
   if remaining<=0:break
   low=request.required_lower+factor*(request.lower-request.required_lower);high=request.required_upper+factor*(request.upper-request.required_upper);centre=(low+high)/2;radius=(high-low)/2
   deadline=min(start+self.budget_ns,time.monotonic_ns()+max(1,int(self.budget_ns*fraction)))
   witness=self.geometry.box(self.origin,centre,radius,deadline_ns=deadline)
   if witness['accepted']:return result('native_full_cell_proved',centre,radius,witness)
  return result('native_slice_or_geometry_refused',witness=witness)

class RegionCache:
 def __init__(self,certificate,*,expected_builder_identity,max_cells=64):
  if type(max_cells)is not int or not 2<=max_cells<=256 or expected_builder_identity!=builder_identity(certificate.context):raise ValueError('independent_bounded_region_cache')
  self.context=certificate.context;self.pair_identity=certificate.pair_identity;self.builder_identity=expected_builder_identity;self.max_cells=max_cells;self._base=len(certificate.centres);self._next=self._base;self._cells=OrderedDict();self._pending=None;self._inflight=None;self._pinned=None;self._events=[];self._last_request_id=0;self.superseded=0;self.refused=0;self._arrays=None;self.invalidated=False;self.closest_refusal=(-math.inf,())
 def queue(self,request):
  if self.invalidated or type(request)is not RegionRequest or request.context!=self.context or request.request_id<=self._last_request_id:raise ValueError('current_monotone_geometry_request')
  self._last_request_id=request.request_id
  if self.covers_domain(request.lower,request.upper):return False
  for existing in(self._inflight,self._pending):
   # Optional requested bounds are not a promised result: a builder may return
   # only the required cell. Preserve newer required geometry outside it.
   if(existing is not None and np.all(existing.lower<=request.lower)and np.all(existing.upper>=request.upper)
      and np.all(existing.required_lower<=request.required_lower)and np.all(existing.required_upper>=request.required_upper)):return False
  if self._pending is not None:self.superseded+=1
  self._pending=request;return True
 def covers_domain(self,low,high):
  if self._arrays is None:return False
  _,centres,radii=self._arrays
  # Coalescing only: never grants permission. Actual contains() stays strict.
  rounding=32*np.finfo(float).eps*(1+abs(centres)+radii)
  return bool(np.any(np.all(np.maximum(abs(low-centres),abs(high-centres))<=radii+rounding,axis=1)))
 def next_request(self):
  if self.invalidated or self._inflight is not None or self._pending is None:return None
  request=self._pending;self._pending=None
  # A completed full cell can make the retained latest request redundant.
  # This coalesces only proved geometry and never grants motion authority.
  if self.covers_domain(request.lower,request.upper):return None
  self._inflight=request;return self._inflight
 def install(self,result):
  request=self._inflight
  if self.invalidated or request is None or type(result)is not RegionBuildResult or result.request_identity!=request.identity or result.builder_identity!=self.builder_identity or result.context!=self.context:raise ValueError('owned_exact_inflight_region_result_required')
  if result.reason!='native_full_cell_proved':self._inflight=None;self.refused+=1;return None
  w=result.native_witness
  if result.centre is None or np.any(result.radius<=0)or type(w.get('accepted'))is not bool or not w.get('accepted')or w.get('model')!=self.context.model or w.get('geometry')!=self.context.geometry or w.get('pairs')!=self.pair_identity or type(w.get('margin_m'))not in(int,float)or not math.isfinite(w.get('margin_m',math.nan))or w['margin_m']<0 or type(w.get('queries'))is not int or w['queries']<=0 or w.get('partition',{}).get('exhausted')or w.get('partition',{}).get('backend')!='native-full-cartesian-twenty-axis-factorized-pairs-v1':raise ValueError('complete_selected_native_cell_witness_required')
  low=result.centre-result.radius;high=result.centre+result.radius
  if np.any(low>request.required_lower+1e-14)or np.any(high<request.required_upper-1e-14)or np.any(low<request.lower-1e-14)or np.any(high>request.upper+1e-14):raise ValueError('cell_matches_requested_geometry_domain')
  if len(self._events)>=128:raise RuntimeError('region_addition_journal_not_drained')
  evicted=[]
  while len(self._cells)>=self.max_cells:
   victim=next((x for x in self._cells if x!=self._pinned),None)
   if victim is None:raise RuntimeError('no_unpinned_region_capacity')
   del self._cells[victim];evicted.append(victim)
  cell_id=self._next;self._next+=1;self._cells[cell_id]=result;self._inflight=None;self._events.append(dict(event='region_cell_installed',cell_id=cell_id,installed_ns=time.monotonic_ns(),request=request.to_dict(),result=result.to_dict(),evicted_cell_ids=evicted,pinned_cell_id=self._pinned,cache_size=len(self._cells),cache_capacity=self.max_cells));self._arrays=(tuple(self._cells),np.stack([r.centre for r in self._cells.values()]),np.stack([r.radius for r in self._cells.values()]));return cell_id
 def contains(self,low,high,tracking,*,pin=True):
  if self._arrays is None:return None
  ids,centres,radii=self._arrays;slack=radii-(np.maximum(abs(low-centres),abs(high-centres))+tracking);mask=np.all(slack>=0,axis=1);matches=np.flatnonzero(mask)
  if not len(matches):
   score=np.min(slack/radii,axis=1);i=int(np.argmax(score));self.closest_refusal=(float(score[i]),tuple(map(int,np.flatnonzero(slack[i]<0))));return None
  cell_id=ids[int(matches[-1])];r=self._cells[cell_id]
  if pin:self._pinned=cell_id;self._cells.move_to_end(cell_id)
  return cell_id,float(r.native_witness['margin_m'])
 def cancel_inflight(self,request_identity,reason):
  if self._inflight is None or self._inflight.identity!=request_identity or type(reason)is not str:raise ValueError('exact_inflight_cancel')
  event=dict(request_identity=request_identity,reason=reason,context=self.context.to_dict());self._inflight=None;self.refused+=1;return event
 def invalidate(self):
  """Fence new extensions/ordinary use; preserve old cells for supported brakes.

  A NEW actual context must still fail the old guard globally. Controlled
  replacement brakes under old assumptions before constructing a new cache.
  """
  self.invalidated=True;self._pending=None;self._inflight=None
 def drain_events(self):
  events=self._events;self._events=[];return events
 @property
 def counts(self):return dict(cells=len(self._cells),pending=int(self._pending is not None),inflight=int(self._inflight is not None),superseded=self.superseded,refused=self.refused,undrained_events=len(self._events))

