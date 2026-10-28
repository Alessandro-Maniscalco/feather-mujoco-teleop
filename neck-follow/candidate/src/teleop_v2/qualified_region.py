"""Immutable numerical coupled full-cell certificates.

The selected builder proves entire Cartesian cells with native complete-pair
geometry. Legacy lever rows remain supported by the pinned certificate schema
and synthetic regression fixtures. No physical-effort guarantee is claimed;
root XY/yaw freedom is restricted to the declared fixed-floor scene."""
from dataclasses import dataclass
import hashlib,json,math
from types import MappingProxyType
from collections.abc import Mapping
import numpy as np

def _thaw(v):
 if isinstance(v,Mapping):return {k:_thaw(x)for k,x in v.items()}
 if isinstance(v,(tuple,list)):return [_thaw(x)for x in v]
 return v
def _freeze(v):
 if isinstance(v,dict):return MappingProxyType({k:_freeze(x)for k,x in v.items()})
 if isinstance(v,list):return tuple(_freeze(x)for x in v)
 return v

CONTEXT_FIELDS=('model','configuration','limits','geometry','scene','tool_payload','coupling')
GROUPS={'left':tuple(range(7)),'right':tuple(range(7,14)),'head':(14,15),'torso':(16,),'steering':(17,18,19)}
def digest(v):return hashlib.sha256(json.dumps(v,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
def immutable(x,shape=None):
 a=np.array(x,dtype=float,copy=True)
 if not np.isfinite(a).all()or(shape is not None and a.shape!=shape):raise ValueError('finite_typed_region_array')
 # bytes-backed arrays cannot be made writable by setting flags.
 return np.frombuffer(a.tobytes(),dtype=float).reshape(a.shape)
@dataclass(frozen=True)
class GuardContext:
 model:str
 configuration:str
 limits:str
 geometry:str
 scene:str
 tool_payload:str
 coupling:str
 def __post_init__(self):
  if any(type(getattr(self,n))is not str or len(getattr(self,n))!=64 or any(c not in'0123456789abcdef'for c in getattr(self,n))for n in CONTEXT_FIELDS):raise ValueError('exact_region_context_digests')
 def to_dict(self):return {n:getattr(self,n)for n in CONTEXT_FIELDS}

@dataclass(frozen=True)
class RegionCertificate:
 context:GuardContext
 centres:np.ndarray
 radii:np.ndarray
 margins:np.ndarray
 levers:np.ndarray
 origin_qpos:np.ndarray
 qpos_ids:tuple
 root_translation_error:float
 root_rotation_error:float
 tracking_error:np.ndarray
 pair_identity:str
 qualification:dict
 def __post_init__(self):
  count=np.asarray(self.centres).shape[0];pairs=np.asarray(self.levers).shape[0]
  if type(self.context)is not GuardContext or not 1<=count<=512 or not 1<=pairs<=65536:raise ValueError('bounded_region_inventory:'+str((count,pairs,type(self.context),GuardContext)))
  for name,shape in(('centres',(count,20)),('radii',(count,20)),('margins',(count,pairs)),('levers',(pairs,20)),('tracking_error',(20,))):object.__setattr__(self,name,immutable(getattr(self,name),shape))
  object.__setattr__(self,'origin_qpos',immutable(self.origin_qpos))
  if type(self.qpos_ids)is not tuple or len(self.qpos_ids)!=20 or len(set(self.qpos_ids))!=20 or any(type(n)is not int or not 0<=n<self.origin_qpos.size for n in self.qpos_ids):raise ValueError('exact_body_qpos_ids')
  if self.origin_qpos.ndim!=1 or self.origin_qpos.size<27 or abs(self.origin_qpos[3:7]@self.origin_qpos[3:7]-1)>1e-8 or np.any(self.levers<0)or np.any(self.tracking_error<=0)or np.any(self.radii<=0):raise ValueError('valid_region_geometry_and_uncertainty')
  if type(self.root_translation_error)not in(int,float)or type(self.root_rotation_error)not in(int,float)or not math.isfinite(self.root_translation_error+self.root_rotation_error)or min(self.root_translation_error,self.root_rotation_error)<=0:raise ValueError('positive_root_uncertainty')
  if type(self.pair_identity)is not str or len(self.pair_identity)!=64 or any(c not in'0123456789abcdef'for c in self.pair_identity):raise ValueError('exact_pair_identity')
  # Keep qualification descriptive only; acceptance comes from compiled numbers.
  object.__setattr__(self,'qualification',_freeze(json.loads(json.dumps(_thaw(self.qualification),allow_nan=False))))
 @property
 def identity(self):return digest(self.to_dict())
 def to_dict(self):
  return dict(schema='coupled-certified-region-v2',context=self.context.to_dict(),centres=self.centres.tolist(),radii=self.radii.tolist(),margins=self.margins.tolist(),levers=self.levers.tolist(),origin_qpos=self.origin_qpos.tolist(),qpos_ids=list(self.qpos_ids),root_translation_error=self.root_translation_error,root_rotation_error=self.root_rotation_error,tracking_error=self.tracking_error.tolist(),pair_identity=self.pair_identity,qualification=_thaw(self.qualification))
 @classmethod
 def from_dict(cls,v,expected_context,expected_sha256):
  if digest(v)!=expected_sha256 or set(v)!={'schema','context','centres','radii','margins','levers','origin_qpos','qpos_ids','root_translation_error','root_rotation_error','tracking_error','pair_identity','qualification'}or v['schema']!='coupled-certified-region-v2':raise ValueError('exact_pinned_region_certificate')
  ctx=GuardContext(**v['context'])
  if ctx!=expected_context:raise ValueError('region_context_changed')
  return cls(ctx,*[tuple(v[n])if n=='qpos_ids'else v[n]for n in('centres','radii','margins','levers','origin_qpos','qpos_ids','root_translation_error','root_rotation_error','tracking_error','pair_identity','qualification')])
 def margin(self,cell,lower,upper):
  if type(cell)is not int or not 0<=cell<len(self.centres):raise ValueError('known_region_cell')
  radius=np.maximum(abs(np.asarray(lower)-self.centres[cell]),abs(np.asarray(upper)-self.centres[cell]))+self.tracking_error
  if np.any(radius>self.radii[cell]):return np.full(self.levers.shape[0],-np.inf)
  return self.margins[cell]-np.einsum('ij,j->i',self.levers,radius,optimize=False)


def compiled_model_digest(model):
 """Cold-path fingerprint; no source/token reuse hides compiled scene mutation."""
 import numbers
 h=hashlib.sha256()
 for label,obj in(('model',model),('option',model.opt)):
  for name in sorted(dir(obj)):
   if name.startswith('_'):continue
   try:value=getattr(obj,name)
   except Exception:continue
   if isinstance(value,np.ndarray):
    h.update((label+'.'+name+':'+str(value.dtype)+':'+str(value.shape)).encode());h.update(value.tobytes(order='C'))
   elif isinstance(value,numbers.Real):
    number=float(value)
    if not math.isfinite(number):raise ValueError('finite_compiled_model')
    h.update((label+'.'+name+':'+repr(number)).encode())
 return h.hexdigest()

def guard_context(configuration,plant,geometry,*,reaction_s=.002):
 """Independently derive a new cold-path token from exact current bindings.

 Model/config/scene/tool changes must be transactional: fence ordinary, finish
 supported braking under OLD assumptions, rest/requalify then switch context.
 Unexpected changes cannot inherit an unsupported old braking guarantee.
 """
 if geometry.model is not plant.model or not 0<=reaction_s<=.065:raise ValueError('matching_region_context_source')
 _,body,dynamics,_=configuration.load();compiled=compiled_model_digest(plant.model.mj)
 return GuardContext(model=plant.model.identity,configuration=configuration.identity,limits=body.identity,geometry=geometry.proof_identity,
  scene=digest(dict(compiled=compiled,root_policy=configuration.root_pose_error_policy,root_errors=configuration.root_errors,pairs=geometry.pair_identity,required=geometry.required.tolist())),
  tool_payload=digest(dict(compiled=compiled,assets=plant.model.manifest,scope='Exactly compiled modeled tool/payload; no physical hardware assumption.')),
  coupling=digest(dict(dynamics=dynamics.identity,actuation=configuration.actuation_timing_policy,root_policy=configuration.root_pose_error_policy,reaction_s=float(reaction_s),physics_s=.002)))

def __getattr__(name):
 if name=='RegionGuard':
  from .region_stopping_guard import RegionGuard
  return RegionGuard
 raise AttributeError(name)


def qualify_stopping_cells(geometry,profile,lower,upper,origin_qpos,context,*,wheel_limits,reaction_s=.002,extension=None,max_cells=512,budget_s=60.):
 """Offline native proof of complete Cartesian cells, not sampled approval.

 Input boxes only choose where to propose cells. EVERY position of each
 admitted cell is checked by the unchanged complete-pair native proof.
 Runtime later checks whole stopping-set containment, never nearest samples.
 """
 import time
 from .body_geometry import BodyGeometry
 if type(geometry)is not BodyGeometry or context.model!=geometry.model.identity or context.geometry!=geometry.proof_identity or context.limits!=profile.identity:raise ValueError('matching_model_geometry_limits_context')
 lo=immutable(lower);hi=immutable(upper)
 if lo.ndim!=2 or lo.shape!=hi.shape or lo.shape[1]!=20 or len(lo)>10000 or np.any(lo>hi):raise ValueError('finite_proposed_stopping_boxes')
 if type(max_cells)is not int or not 1<=max_cells<=512 or not 0<budget_s<=120:raise ValueError('bounded_offline_cell_budget')
 ext=immutable(np.r_[np.full(14,.06),.15,.15,.005,.2,.2,.2]if extension is None else extension,(20,))
 if np.any(ext<0):raise ValueError('nonnegative_cell_extension')
 centres=[];radii=[];margins=[];proofs=[];refused=[];started=time.monotonic();attempts=0
 for i,(low,high)in enumerate(zip(lo,hi)):
  if centres and np.any(np.all((low-profile.tracking_error>=np.array(centres)-np.array(radii))&(high+profile.tracking_error<=np.array(centres)+np.array(radii)),axis=1)):continue
  if time.monotonic()-started>budget_s or len(centres)>=max_cells:raise TimeoutError('offline_region_budget_or_cells_exhausted:'+str((len(centres),i,time.monotonic()-started)))
  for scale in(1.,.25,0.):
   left=low-profile.tracking_error-ext*scale;right=high+profile.tracking_error+ext*scale
   centre=(left+right)/2;radius=(right-left)/2
   t=time.perf_counter_ns();result=geometry.box(origin_qpos,centre,radius,deadline_ns=t+20000000);attempts+=1
   if result['accepted']:
    centres.append(centre);radii.append(radius);margins.append([result['margin_m']]);proofs.append(dict(input_box=i,scale=scale,margin_m=result['margin_m'],queries=result['queries'],partition=result['partition']));break
  else:refused.append(i)
 if not centres:raise ValueError('no_qualified_full_cells')
 qualification=dict(method='native-full-cartesian-cells-v1',wheel_limits_identity=wheel_limits.identity,reaction_s=float(reaction_s),original_pair_count=len(geometry.first),original_pair_identity=geometry.pair_identity,proofs=proofs,refused_input_boxes=refused,attempts=attempts,offline_seconds=time.monotonic()-started,requested_extension=ext.tolist(),input_box_count=len(lo),assurance='Every entire Cartesian cell proved by unchanged complete-pair native factorized geometry, including existing held/root clearances. Input samples choose cells only. Finite-jerk independent stops plus tracking must be wholly inside a cell before actuation.',reaction_assumption='MuJoCo advances only by guarded2ms intervals. Brake available next interval independently of received-Stop65ms wall deadline; no dynamics progress during owner stall. Hardware reaction unqualified.',scene='Exactly compiled modeled scene with proved fixed-floor planar XY/yaw/wheel-roll invariance; no unknown obstacles.',sampled_test_is_not_universal_proof=True)
 return RegionCertificate(context,np.array(centres),np.array(radii),np.array(margins),np.zeros((1,20)),geometry._origin(origin_qpos),tuple(int(n)for n in geometry.qids),geometry.root_translation,geometry.root_rotation,profile.tracking_error,geometry.pair_identity,qualification)
