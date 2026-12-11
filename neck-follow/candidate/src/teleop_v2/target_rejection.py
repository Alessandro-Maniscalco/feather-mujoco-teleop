"""Simple opt-in arm target rejection in robot-base metres/radians.

Call after existing authenticated session/grab/domain admission. This helper
never grants authority, rewrites a source/deadline or commands a plant. Rejected
samples do not enter history. The owner performs the affected-side local Hold.
"""
from dataclasses import dataclass
import math
import numpy as np

@dataclass(frozen=True)
class TargetLimits:
 position_jump_m:float=.20
 orientation_jump_rad:float=1.5
 linear_velocity_m_s:float=2.0
 original_lifetime_ns:int=200_000_000
 def __post_init__(self):
  if any(not math.isfinite(x) or x<=0 for x in (self.position_jump_m,self.orientation_jump_rad,self.linear_velocity_m_s)) or type(self.original_lifetime_ns)is not int or self.original_lifetime_ns<=0:raise ValueError('positive_target_limits_required')

class TargetValidator:
 def __init__(self,*,source_clock_rate_bound_ppm,limits=TargetLimits()):
  if type(source_clock_rate_bound_ppm)is not int or not 0<=source_clock_rate_bound_ppm<=10000:raise ValueError('original_source_clock_rate_bound_required')
  self.limits=limits;self.rate=source_clock_rate_bound_ppm;self.history={};self.last_detail={}
 def _reject(self,reason):self.last_detail['reason']=reason;return reason
 def check_current(self,intent,measured_fk,now_ns,*,allow_position_lag=False):
  """Stateless recheck before asynchronous commit; does not advance history."""
  self.last_detail=dict(channel=getattr(intent,'channel',None),source_original_ns=getattr(getattr(intent,'source',None),'original_ns',None),sequence=getattr(intent,'sequence',None),position_limit_m=self.limits.position_jump_m,orientation_limit_rad=self.limits.orientation_jump_rad,velocity_limit_m_s=self.limits.linear_velocity_m_s,source_clock_rate_bound_ppm=self.rate)
  try:
   p=np.asarray(intent.goal.position,dtype=float);q=np.asarray(intent.goal.orientation,dtype=float);current=np.asarray(measured_fk[0],dtype=float);rotation=np.asarray(measured_fk[1],dtype=float)
   if p.shape!=(3,) or q.shape!=(4,) or current.shape!=(3,) or rotation.shape!=(3,3) or not all(np.isfinite(v).all() for v in (p,q,current,rotation)):return self._reject('target_nonfinite')
   norm=float(q@q)
   if abs(norm-1)>2e-6:return self._reject('target_orientation_invalid')
   source=intent.source
   if type(now_ns)is not int or now_ns<0 or type(source.original)is not int or not source.valid(now_ns,source.clock_epoch):return self._reject('target_source_clock')
   if source.upper_age(now_ns)>=self.limits.original_lifetime_ns:return self._reject('target_source_stale')
   position=math.dist(p,current);self.last_detail['position_delta_m']=position
   if position>self.limits.position_jump_m and not allow_position_lag:return self._reject('target_pose_jump')
   x,y,z,w=q/math.sqrt(norm);target=np.array(((1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)),(2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)),(2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y))))
   angle=math.acos(max(-1.,min(1.,(float(np.sum(rotation*target))-1)/2)));self.last_detail['orientation_delta_rad']=angle
   if angle>self.limits.orientation_jump_rad:return self._reject('target_orientation_jump')
   return None
  except (AttributeError,TypeError,ValueError,OverflowError):return self._reject('target_nonfinite')
 def check(self,intent,measured_fk,now_ns,*,track_position_lag=False):
  """Validate a newest target before IK; originals, never receipt intervals."""
  side=getattr(intent,'channel',None);context=(getattr(intent,'stamp',None),getattr(getattr(intent,'source',None),'clock_epoch',None));old=self.history.get(side)
  continuous=old is not None and old[0]==context
  reason=self.check_current(intent,measured_fk,now_ns,allow_position_lag=track_position_lag and continuous)
  if reason:return reason
  position=tuple(float(x) for x in intent.goal.position);orientation=tuple(float(x) for x in intent.goal.orientation);original=intent.source.original
  if continuous:
   _,last_original,last_sequence,last_position,last_orientation=old
   if original==last_original:
    if (intent.sequence,position,orientation)==(last_sequence,last_position,last_orientation):return None
    return self._reject('target_source_replay')
   if original<last_original or intent.sequence<=last_sequence:return self._reject('target_source_order')
   displacement=math.dist(position,last_position)
   if track_position_lag and displacement>self.limits.position_jump_m:return self._reject('target_pose_jump')
   speed=displacement*(1+self.rate/1_000_000)/((original-last_original)/1_000_000_000);self.last_detail['linear_velocity_m_s']=speed
   if speed>self.limits.linear_velocity_m_s:return self._reject('target_linear_velocity')
  # Context is an already domain-validated fresh grab/session. First sample has
  # no invented twist; the current measured pose jump gate still applies.
  self.history[side]=(context,original,intent.sequence,position,orientation)
  return None
 def reset(self,side):self.history.pop(side,None)
