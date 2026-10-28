"""Continuous originals with a small live debug window. No disk on owner path."""
from dataclasses import asdict
from collections import deque
import gc,pickle,threading,time
import numpy as np
from teleop_v2.diagnostics import TraceSink,sanitized
class StreamTrace:
 def __init__(self,recorder,directory,*,stream_metadata=None):
  metadata={'encoding':'owned-pickle5'};metadata.update({}if stream_metadata is None else stream_metadata)
  self.recorder=recorder;self.stream=recorder.stream('runtime-events',metadata)
  self.incidents=TraceSink(directory,max_events=8192);self.tail=0;self.drops=0
 def record(self,event):
  clean=sanitized(event);ok=self.recorder.offer(self.stream,pickle.dumps(clean,protocol=5))
  if self.tail:
   ok=self.incidents.record(clean)and ok;self.tail-=1
  else:self.incidents.pre.append(clean)
  self.drops+=not ok;return ok
 def fault(self,reason,event,**kwargs):
  ok=self.incidents.fault(reason,event,**kwargs);self.tail=8
  return self.recorder.offer(self.stream,pickle.dumps(dict(kind='fault-trigger',reason=reason,event=event,**kwargs),protocol=5))and ok
 def close(self):return dict(incidents=self.incidents.close(),stream=self.stream,stream_drops=self.drops,normal_history='complete original runtime-events stream; incident JSON retains original pre/post windows')
class StreamSubsteps:
 def __init__(self,runtime,recorder):
  from teleop_v2.physics_record import dtype_for,MODES
  self.runtime,self.recorder=runtime,recorder;self.original=runtime.plant.step;self.MODES=MODES
  m=runtime.model.mj;dtype=dtype_for(m.nq,m.nv);self.row=np.zeros(1,dtype=dtype);self.sample=self.row[0];self.sample['authority'][:,2:7]=-1
  self.stream=recorder.stream('physics-substeps',dict(encoding='physics-fixed-layout-v1',nq=m.nq,nv=m.nv,physics_period_ns=2_000_000,record_bytes=dtype.itemsize))
  self.count=self.drops=0;self.clocks=[None]*3;self.authorities=[None]*3;runtime.plant.step=self.step
 def authority(self,index,reference,source,commits):
  # Cache only immutable source identity/time values. Reference mode, deadline,
  # finite progress and counters are copied from their actual current owner.
  r=self.sample;row=r['authority'][index]
  if self.authorities[index] is not source:
   self.authorities[index]=source
   if source is None:row[2:6]=-1
   else:row[2:6]=(source.original,source.earliest_ns,source.latest_ns,source.proof_expires_ns)
  if self.clocks[index]!=(None if source is None else source.clock_epoch):
   self.clocks[index]=None if source is None else source.clock_epoch
   encoded=b''if source is None else source.clock_epoch.encode('utf8')
   if len(encoded)>256:raise ValueError('source_clock_record_bound')
   r['clock'][index]=encoded;row[8]=len(encoded)
  row[0]=self.MODES[reference.mode];row[1]=reference.deadline_ns;row[6]=-1 if reference.pursuit_budget_ns is None else reference.pursuit_budget_ns;row[7]=commits
 def step(self,reference):
  o=self.original(reference);runtime=self.runtime;r=self.sample
  r['times']=(o.sample_ns,round(o.simulation_time_s*1e9));r['qpos']=o.qpos;r['qvel']=o.qvel;r['qacc']=o.qacc
  r['measured'][0]=o.arm_position;r['measured'][1]=o.arm_velocity;r['measured'][2]=o.arm_acceleration;r['measured'][3]=o.arm_effort;r['measured'][4]=o.actuator_force[runtime.model.actuator_ids]
  for i,side in enumerate(('left','right')):
   ref=runtime.references[side];self.authority(i,ref,runtime.committed_sources[side],runtime.stats['arm_commits'][side])
   r['reference'][0,i*7:(i+1)*7]=ref.state.position;r['reference'][1,i*7:(i+1)*7]=ref.state.velocity;r['reference'][2,i*7:(i+1)*7]=ref.state.acceleration
  if runtime.neck is not None:
   head=runtime.neck;g=head.geometry;n=head.reference
   self.authority(2,n,None if head.committed is None else head.committed['source'],head.stats['commits'])
   r['neck'][0]=o.qpos[g.qids];r['neck'][1]=o.qvel[g.dofs];r['neck'][2]=o.qacc[g.dofs];r['neck'][3]=runtime.plant.data.qfrc_actuator[g.dofs]
   r['neck'][4]=n.state.position;r['neck'][5]=n.state.velocity;r['neck'][6]=n.state.acceleration
  ok=self.recorder.offer(self.stream,self.row.tobytes());self.drops+=not ok;self.count+=1;return o
class GCAudit:
 """Stage bounded original GC events; only the owner drains the recorder.

 GC can run inside a recorder offer or on another interpreter thread. Its
 callback must never publish, pickle, wait or perform disk work. A drain takes
 only its initial pending count; GC triggered by that drain waits for the next.
 """
 def __init__(self,recorder,*,capacity=64):
  if type(capacity)is not int or not 1<=capacity<=64:raise ValueError('bounded_gc_audit_capacity_required')
  self.recorder=recorder;self.capacity=capacity;self.owner_thread=threading.get_ident()
  self.pending=deque();self.started=None;self.observed=self.recorded=self.overflow=self.offer_drops=self.callback_drops=0;self.error=None;self.closed=False;self._callback_lock=threading.Lock()
  self.stream=recorder.stream('gc-events',{'encoding':'owned-pickle5'})
  self.callback=self._callback;gc.callbacks.append(self.callback)
 def _callback(self,phase,info):
  stamp=time.monotonic_ns()
  if self.closed:return
  if not self._callback_lock.acquire(False):self.callback_drops+=1;return
  try:
   if self.closed:return
   if phase=='start':self.started=stamp
   elif self.started is not None:
    started=self.started;self.started=None;self.observed+=1
    if len(self.pending)>=self.capacity:self.overflow+=1;return
    self.pending.append(dict(original_ns=stamp,started_ns=started,elapsed_ns=stamp-started,generation=info['generation'],collected=info['collected'],uncollectable=info['uncollectable']))
  finally:self._callback_lock.release()
 def drain(self):
  if threading.get_ident()!=self.owner_thread:raise RuntimeError('gc_audit_owner_drain_required')
  for _ in range(len(self.pending)):
   row=self.pending.popleft()
   try:ok=self.recorder.offer(self.stream,pickle.dumps(row,protocol=5))
   except Exception as exc:ok=False;self.error=type(exc).__name__
   self.recorded+=bool(ok);self.offer_drops+=not ok
  return self.overflow==self.offer_drops==self.callback_drops==0 and self.error is None
 def close(self):
  if self.closed:return self.final
  if threading.get_ident()!=self.owner_thread:raise RuntimeError('gc_audit_owner_drain_required')
  # Withdraw admission before removing registration. Never wait for a paused
  # foreign callback: an admitted callback/partial collection makes close fail.
  self.closed=True;gc.callbacks.remove(self.callback)
  acquired=self._callback_lock.acquire(False);callback_inflight=not acquired
  if acquired:self._callback_lock.release()
  unfinished_collection=self.started is not None
  self.drain()
  self.final=dict(stream=self.stream,capacity=self.capacity,observed=self.observed,recorded=self.recorded,overflow=self.overflow,offer_drops=self.offer_drops,callback_drops=self.callback_drops,pending=len(self.pending),error=self.error,callback_inflight=callback_inflight,unfinished_collection=unfinished_collection,
   scope='GC callbacks admitted before close withdraws registration; unadmitted callbacks after that boundary are excluded; admitted in-flight callbacks fail completeness')
  self.final['drained']=(self.observed==self.recorded and not self.pending and self.overflow==self.offer_drops==self.callback_drops==0 and self.error is None and not callback_inflight and not unfinished_collection)
  return self.final
