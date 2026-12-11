"""Bounded local IK replacement; lifecycle work never runs on actuator owner.

Construct after initial workers and before affinity. Owner calls service before
its existing _arms loop, identity when naming jobs, and close AFTER control ends
but BEFORE closing active workers/lifetime. No authority/deadline is restored.
"""
from collections import deque
from dataclasses import dataclass
from queue import Queue,Empty
import threading,time

SIDES=('left','right')
@dataclass(frozen=True)
class Rebuilt:
 side:str
 generation:int
 worker:object
 error:str|None
 retired:dict|None

class ArmWorkerRecovery:
 def __init__(self,runtime,*,factory=None,ready_timeout_s=2.,max_restarts=64):
  if not 0<ready_timeout_s<=5 or type(max_restarts)is not int or not 1<=max_restarts<=64:raise ValueError('bounded_recovery_policy')
  self.runtime=runtime;self.factory=factory or self._new_worker;self.ready_timeout_s=ready_timeout_s;self.max_restarts=max_restarts
  self.requests={s:Queue(1) for s in SIDES};self.results={s:Queue(1) for s in SIDES};self.generation={s:0 for s in SIDES};self.phase={s:'active' if s in runtime.workers else 'absent' for s in SIDES};self.stop=threading.Event();self.closed=False;self.attempts=0;self.history=deque(maxlen=128);self.cleanup=None
  self.threads={s:threading.Thread(target=self._manage,args=(s,),name='minimal-ik-recovery-'+s,daemon=True) for s in SIDES}
  for thread in self.threads.values():thread.start()
 def _new_worker(self,side,generation):
  from teleop_v2 import lifetime
  from teleop_v2.ik_targets import ik_target_factory
  from teleop_v2.workers import LatestWorker
  scope=lifetime._current
  if scope is not None and (scope.closed or len(scope.children)>=lifetime.MAX_CHILDREN):raise RuntimeError('finite_lifetime_registration_capacity')
  return LatestWorker(ik_target_factory,self.runtime.configuration,side,bool(self.runtime.gripper_control),name='minimal-ik-'+side)
 @staticmethod
 def available(worker):
  # Only preopened/shared liveness: no filesystem path lookup, close or join.
  try:return worker.process.is_alive() and not worker.stop.is_set() and worker.health.value>=0 and getattr(worker,'last_submission_error',None)!='owned_worker_unavailable'
  except (AttributeError,ValueError,OSError):return False
 @staticmethod
 def ready(worker):return worker.ready.is_set() and worker.health.value==1
 def identity(self,side,serial):return f'minimal-{side}-g{self.generation[side]}-{serial}'
 def _fence(self,side,now,reason):
  rt=self.runtime;rt.body.brake(side);rt.pending.pop(side,None);rt.submitted.pop(side,None);rt.arm_intents[side]=None;rt.sources[side]=None
  rt.supervisor._brake(side,reason,now,invalidate=True)
  rt.events.append(dict(kind='ik_worker_recovery',side=side,now=now,phase=reason,worker_generation=self.generation[side]))
 def _request(self,side,worker,now):
  old_leader=getattr(getattr(worker,'leader',None),'identity',None)
  self.generation[side]+=1;self._fence(side,now,'ik_worker_unavailable');self.runtime.workers.pop(side,None)
  self.history.append(dict(side=side,generation=self.generation[side],phase='fenced',old_leader=old_leader))
  build=self.attempts<self.max_restarts
  if build:self.attempts+=1
  self.phase[side]='rebuilding' if build else 'capacity';self.requests[side].put_nowait((self.generation[side],worker,build))
 def service(self,now):
  """Owner-only bounded work, at most two results and two failure fences."""
  if self.closed:return
  for side in SIDES:
   try:result=self.results[side].get_nowait()
   except Empty:result=None
   if result is not None:
    if result.generation!=self.generation[side]:raise RuntimeError('unexpected_recovery_generation')
    self.history.append(dict(side=side,generation=result.generation,error=result.error,retired=result.retired,new_leader=getattr(getattr(result.worker,'leader',None),'identity',None)))
    if result.worker is None:self.phase[side]='capacity' if result.error=='bounded_restart_capacity' else 'failed'
    else:
     if self.runtime.supervisor.channels[side].grabbed:self._fence(side,now,'ik_worker_replaced_fresh_grab_required')
     self.runtime.workers[side]=result.worker;self.phase[side]='active'
   worker=self.runtime.workers.get(side)
   if worker is not None and not self.available(worker):self._request(side,worker,now)
   elif self.phase[side]=='failed' and self.runtime.supervisor.channels[side].grabbed:self._request(side,None,now)
   elif self.phase[side] in ('rebuilding','failed','capacity') and self.runtime.supervisor.channels[side].grabbed:self._fence(side,now,'ik_worker_not_ready')
 def _manage(self,side):
  while not self.stop.is_set():
   try:generation,old,build=self.requests[side].get(timeout=.02)
   except Empty:continue
   worker=None;retired=None;error=None
   try:
    if old is not None:retired=old.close()
    if self.stop.is_set():continue
    if not build:
     self.results[side].put_nowait(Rebuilt(side,generation,None,'bounded_restart_capacity',retired));continue
    until=time.monotonic()+self.ready_timeout_s;worker=self.factory(side,generation)
    while not self.stop.is_set() and self.available(worker) and not self.ready(worker) and time.monotonic()<until:self.stop.wait(.005)
    if self.stop.is_set() or time.monotonic()>=until or not self.available(worker) or not self.ready(worker):raise RuntimeError('replacement_unavailable_or_not_ready')
   except Exception as exc:
    error=(type(exc).__name__+':'+str(exc))[:256]
    if worker is not None:
     try:worker.close()
     except Exception as cleanup_error:error+=';cleanup:'+type(cleanup_error).__name__
    worker=None
   if self.stop.is_set():
    if worker is not None:worker.close()
   else:self.results[side].put_nowait(Rebuilt(side,generation,worker,error,retired))
 def close(self,timeout_s=2.):
  """Call outside control. Fail cleanup explicitly if a constructor is stuck."""
  if self.cleanup is not None:return self.cleanup
  if not 0<timeout_s<=5:raise ValueError('bounded_recovery_shutdown')
  self.closed=True;self.stop.set();until=time.monotonic()+timeout_s
  for thread in self.threads.values():thread.join(max(0,until-time.monotonic()))
  unpublished=[]
  for side in SIDES:
   if not self.threads[side].is_alive():
    try:_,old,_=self.requests[side].get_nowait()
    except Empty:old=None
    if old is not None:unpublished.append(dict(side=side,retired=old.close()))
  for side in SIDES:
   try:result=self.results[side].get_nowait()
   except Empty:continue
   if result.worker is not None:unpublished.append(dict(side=side,cleanup=result.worker.close()))
  self.cleanup=dict(complete=all(not t.is_alive() for t in self.threads.values()),threads={s:t.is_alive() for s,t in self.threads.items()},attempts=self.attempts,history=list(self.history),unpublished=unpublished)
  return self.cleanup
