"""Optional owned-thread call spans. Observation only, no disk or authority."""
import time

class OwnerCallTiming:
 def __init__(self,entries):
  self.bindings=[];self.rows={}
  for obj,name,label in entries:
   original=getattr(obj,name)
   if not callable(original):raise TypeError('observed_callable_required')
   wrapper=self._wrap(original,label);setattr(obj,name,wrapper);self.bindings.append((obj,name,original,wrapper))
 def _wrap(self,original,label):
  def observed(*args,**kwargs):
   wall=time.monotonic_ns();cpu=time.thread_time_ns()
   try:return original(*args,**kwargs)
   finally:
    elapsed=time.monotonic_ns()-wall;used=time.thread_time_ns()-cpu
    row=self.rows.setdefault(label,dict(calls=0,wall_ns=0,thread_cpu_ns=0));row['calls']+=1;row['wall_ns']+=elapsed;row['thread_cpu_ns']+=used
  return observed
 def begin(self):self.rows.clear()
 def snapshot(self):return {k:dict(v)for k,v in self.rows.items()}
 def close(self):
  for obj,name,original,wrapper in reversed(self.bindings):
   if getattr(obj,name)is not wrapper:raise RuntimeError('owned_observer_binding_changed')
   setattr(obj,name,original)
  self.bindings.clear()
