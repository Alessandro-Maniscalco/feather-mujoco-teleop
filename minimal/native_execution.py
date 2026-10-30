"""Native execution of existing owner-generated programmes and immutable originals."""
from pathlib import Path
import sys,time,ctypes as ct
import numpy as np,ruckig
from native_driver.sdk import Driver
from teleop_v2.motion import JointState
from teleop_v2.plant import Observation
from teleop_v2.body_plant import BodyObservation
from teleop_v2.body_dynamics import GuardResult
from teleop_v2.body_groups import GROUPS,INDICES
NAMES=tuple(GROUPS)+('wheels',)
IX=tuple(INDICES[n]for n in GROUPS)+(slice(20,23),)
MODES=('hold','pursuit','braking')
def execution_paths():
 root=Path(__file__).resolve().parent
 return(root/'native_driver/sdk.py',root/'native_driver/driver.c',root/'build/native-driver/BUILD_V1.json',root/'build/native-driver/driver.so',Path(__file__).resolve())
def freeze(a):
 a=np.array(a,dtype=float,copy=True);a.flags.writeable=False;return a
def state(a):return JointState(*(freeze(x)for x in a))
def horizon(source,lifetime):return min(source.earliest_ns+lifetime,source.proof_expires_ns)if source is not None else 0
class NativeExecution:
 def __init__(self,rt,initial_positions=None):
  profile=getattr(rt,'latency_profile',None)
  driver_options={} if profile is None or profile.name=="local-v1" else {"input_lifetime_ns":profile.input_ns}
  driver=Driver(rt.plant,collision=False,**driver_options) if initial_positions is None else Driver(rt.plant,collision=False,initial_positions=initial_positions,**driver_options)
  try:
   self.rt=rt;self.driver=driver;self.sent=[None]*6;self.sources=[None]*6;self.sequence=0
   self.stop_generation=rt.supervisor.stop_generation;self.reset_serial=rt.supervisor._reset_serial
   self._saved_sent=[None]*6;self._saved_sources=[None]*6;self._rearm_pending=False
   self.execution_artifacts=driver.execution_artifacts+(Path(__file__).resolve(),)
  except BaseException as error:
   try:driver.close()
   except BaseException as cleanup:
    raise BaseExceptionGroup('native_execution_initialization_and_cleanup_failed',[error,cleanup]) from error
   raise
 def close(self):self.driver.close()
 def rearm_at_rest(self):
  s=self.rt.supervisor
  if s.stop_latched or not self.rt.at_rest(time.monotonic_ns()):return False
  changed=self.stop_generation!=s.stop_generation
  if changed and (s._reset_serial<=self.reset_serial or
      s._acknowledged_reset!=(s.stop_generation,s._reset_serial)):return False
  if self._rearm_pending:return False
  for i in range(6):self._saved_sent[i]=self.sent[i];self._saved_sources[i]=self.sources[i]
  old_generation,old_reset=self.stop_generation,self.reset_serial
  if not self.driver.rearm_at_rest(changed):return False
  self._saved_generation,self._saved_reset=old_generation,old_reset;self._rearm_pending=True
  self._rearm_identity=(s.owner,s.session_epoch,s.stop_generation,s._reset_serial)
  self.stop_generation=s.stop_generation;self.reset_serial=s._reset_serial
  for i in range(6):self.sent[i]=self.sources[i]=None
  return True
 def commit_rearm(self):
  if self._rearm_pending:self.driver.commit_rearm();self._rearm_pending=False
 def rollback_rearm(self):
  if not self._rearm_pending:return True
  s=self.rt.supervisor
  if s.stop_latched or (s.owner,s.session_epoch,s.stop_generation,s._reset_serial)!=self._rearm_identity:
   self.commit_rearm();return True
  restored=self.driver.rollback_rearm()
  if restored:
   self.stop_generation,self.reset_serial=self._saved_generation,self._saved_reset
   for i in range(6):self.sent[i]=self._saved_sent[i];self.sources[i]=self._saved_sources[i]
  else:self.driver.commit_rearm()
  self._rearm_pending=False
  return restored
 def refs(self):return [self.rt.body._refs[n]for n in GROUPS]+[self.rt.wheels.reference]
 def feedback(self):
  rt=self.rt;s=rt.supervisor
  def channel(side):
   o=s.channels[side].observation
   return min(horizon(t,250_000_000)for t in o.field_times)if o is not None else 0
  left,right=channel('left'),channel('right');health=[left,right,*([min(left,right)]*4)]
  leases={}if rt.actions is None else rt.actions._leases
  for g in range(6):
   keys=['focus:global']+(['tracking:'+NAMES[g],'grip:'+NAMES[g]]if g<2 else ['tracking:left','tracking:right'])
   for key in keys:
    cursor=leases.get(key)
    if cursor is not None:health[g]=min(health[g],horizon(cursor.source,rt.latency_profile.input_ns))
   src=self.sources[g]
   if src is not None:health[g]=min(health[g],src.proof_expires_ns)
  frame=s.presentation;capture=None if frame is None else s.resolve_capture(frame.reference)
  if rt.collision_recovery:
   now=time.monotonic_ns()
   recovery_sources=[rt._recovery_state_source(key,now) for key in ('y:global','focus:global','tracking:left','tracking:right')]
   deadline=min(horizon(source,rt.latency_profile.held_y_ns) for source in recovery_sources)
   health=[min(value,deadline)for value in health]
   # Each arm's physical grab remains an original 200 ms recovery witness.
   for g,side in enumerate(('left','right')):
    grip=rt._recovery_state_source('grip:'+side,now)
    health[g]=min(health[g],horizon(grip,rt.latency_profile.held_y_ns))
  video=0 if frame is None or capture is None else min(frame.valid_until_ns,horizon(capture,rt.latency_profile.video_ns))
  return np.array(health,np.int64),video
 def export(self,r,g):
  independent=g==5 and getattr(r,'policy',None)=='independent_axis_v1'
  executor=r if g!=5 or independent else r._scalar
  executor._sync()
  traj=ruckig.Trajectory(len(executor.state.position))
  result=executor.otg.calculate(executor.request,traj)
  if result not in(ruckig.Result.Working,ruckig.Result.Finished):raise ValueError('native_ruckig_refused')
  packed=np.zeros((3 if g==5 else len(r.state.position),64))
  for j in range(len(packed)):
   p=traj.profiles[0][j if g!=5 or independent else 0]
   if p.accel.duration!=0:raise ValueError('unsupported_target_acceleration_prefix')
   phases=[(t,p.brake.p[k],p.brake.v[k],p.brake.a[k],p.brake.j[k])for k,t in enumerate(p.brake.t)if t]
   phases+=list(zip(p.t,p.p,p.v,p.a,p.j))
   if len(phases)>9:raise ValueError('bounded_native_programme')
   packed[j,:5]=[len(phases),traj.duration,p.pf,p.vf,p.af]
   for k,phase in enumerate(phases):packed[j,5+5*k:10+5*k]=phase
   packed[j,61]=executor.velocity_control
   if g==5 and independent:
    # The C driver uses this scale for rejection and all native brake paths.
    packed[j,60]=1.
   elif g==5:
    basis=r._basis[j];anchor=r._anchor[j]
    packed[j,2]=anchor+basis*packed[j,2]
    packed[j,3:5]*=basis
    packed[j,60]=basis
    for k in range(len(phases)):
     packed[j,6+5*k]=anchor+basis*packed[j,6+5*k]
     packed[j,7+5*k:10+5*k]*=basis
  return packed
 def flush(self):
  rt=self.rt;d=self.driver;p=rt.plant;refs=self.refs();versions=[rt.body._revisions[n]for n in GROUPS]+[rt.wheels.revision]
  # Snapshot authorized generations before any programme export/allocation.
  generations=[d.lib.driver_generation(d.ctx,g)for g in range(6)]
  if rt.supervisor.stop_latched:d.signal(stop=True)
  if rt.collision_recovery:d.set_collision_coverage(rt._collision_deadline(None,time.monotonic_ns()))
  for g,r in enumerate(refs):
   if versions[g]==self.sent[g]:continue
   if r.mode!='pursuit':
    d.signal(1<<g);self.sent[g]=versions[g];continue
   packed=np.zeros((23,64));meta=np.zeros(37,np.int64);self.sequence+=1
   try:packed[IX[g]]=self.export(r,g)
   except Exception as error:
    rt.body.brake(NAMES[g])if g<5 else rt.wheels.brake();d.signal(1<<g)
    rt.events.append(dict(kind='native_programme_rejected',group=NAMES[g],stage='export',sequence=self.sequence,
      deadline_ns=r.deadline_ns,now_ns=time.monotonic_ns(),error=type(error).__name__))
    continue
   parking=bool(rt.operations.parking and g<5 and rt.sources[NAMES[g]]is None and r.deadline_ns==rt.operations.operation.deadline_ns)
   src=rt.sources[NAMES[g]]if g<5 else rt.wheel_source;old=self.sources[g];self.sources[g]=src;health,video=self.feedback()
   budget=(0 if parking else rt.budgets[NAMES[g]]if g<5 else rt.wheel_budget)
   meta[g*6:g*6+6]=[r.deadline_ns,budget,health[g],generations[g],self.sequence,int(parking)];meta[36]=video
   rejected=d.lib.driver_install(d.ctx,packed.ctypes.data,meta.ctypes.data,1<<g)
   if rejected:
    self.sources[g]=old
    if g<5:rt.sources[NAMES[g]]=old;rt.body.brake(NAMES[g])
    else:rt.wheel_source=old;rt.wheels.brake()
    rt.events.append(dict(kind='native_programme_rejected',group=NAMES[g],stage='install',sequence=self.sequence,
      deadline_ns=r.deadline_ns,now_ns=time.monotonic_ns(),rejected=int(rejected),meta=tuple(int(v)for v in meta[g*6:g*6+6])))
   self.sent[g]=rt.body._revisions[NAMES[g]]if g<5 else rt.wheels.revision
  health,video=self.feedback();d.lib.driver_health(d.ctx,health.ctypes.data,video)
 def sync(self,values,metadata):
  rt=self.rt;refs=self.refs()
  for g,r in enumerate(refs):
   a=values[:,IX[g]]
   codes=[int(metadata[5+6*j+3])for j in range(23)[IX[g]]]
   mode='pursuit'if 1 in codes else'braking'if 2 in codes else'hold'
   changed=mode!=r.mode
   if g==5 and getattr(r,'policy',None)=='independent_axis_v1':
    r.native_sync(state(a),mode)
   else:
    r.state=state(a);r.mode=mode;r._candidate=None
   j=list(range(23))[IX[g]][0];budget=int(metadata[5+6*j+1]);r.pursuit_budget_ns=budget if mode=='pursuit'else None
   if g<5:
    rt.budgets[NAMES[g]]=max(0,budget)
    if changed:rt.body._revisions[NAMES[g]]+=1
    self.sent[g]=rt.body._revisions[NAMES[g]]
   else:
    rt.wheel_budget=max(0,budget)
    if changed:rt.wheels.revision+=1
    self.sent[g]=rt.wheels.revision
    scalar=getattr(r,'_scalar',None)
    if scalar is not None:
     k=int(np.argmax(abs(r._basis)))
     r._scalar.state=state(np.array([[(r.state.position[k]-r._anchor[k])/r._basis[k]],[r.state.velocity[k]],[r.state.acceleration[k]]]))
  rt.body._state_key=None
 def measurements(self,row):
  rt=self.rt;p=rt.plant;m=p.model.mj
  # Each native row is copied once: published observations and references are
  # immutable views of that private snapshot, not views of the driver buffer.
  # Fancy-indexed measured vectors own their arrays and are also frozen.
  def readonly(a):a.flags.writeable=False;return a
  for source,stamps in zip(row['raw'],row['stamps']):
   raw=source.copy();raw.flags.writeable=False
   values=source[4:73].reshape(3,23);reference=raw[4:73].reshape(3,23);offset=73
   qpos=raw[offset:offset+m.nq];offset+=m.nq;qvel=raw[offset:offset+m.nv];offset+=m.nv;qacc=raw[offset:offset+m.nv];offset+=m.nv;force=raw[offset:offset+m.nu];offset+=m.nu;effort=raw[offset:offset+m.nv];offset+=m.nv
   wrists={}
   for side in ('left','right'):wrists[side]=(raw[offset:offset+3],raw[offset+3:offset+12].reshape(3,3));offset+=12
   base=raw[offset:offset+3];rotation=raw[offset+3:offset+12].reshape(3,3)
   o=Observation(int(stamps[1]),float(raw[1]),int(raw[2]),p.model.identity,qpos,qvel,qacc,force,readonly(qpos[p.model.qpos_ids]),readonly(qvel[p.model.dof_ids]),readonly(qacc[p.model.dof_ids]),wrists,readonly(effort[p.model.dof_ids]),base,rotation)
   body=JointState(readonly(qpos[p.body_qids]),readonly(qvel[p.body_dofs]),readonly(qacc[p.body_dofs]));wheels=JointState(readonly(qpos[p.wheel_qids]),readonly(qvel[p.wheel_dofs]),readonly(qacc[p.wheel_dofs]))
   measured=BodyObservation(o,body,wheels,readonly(effort[p.body_dofs]),readonly(effort[p.wheel_dofs]),True)
   br=JointState(*(reference[k,:20] for k in range(3)));wr=JointState(*(reference[k,20:] for k in range(3)))
   flag=int(stamps[2]);reasons=tuple(name for bit,name in ((1,'invalid_reference'),(2,'body_joint_position'),(4,'body_velocity'),(8,'body_effort'),(16,'nonfinite_body_observation'),(32,'nonadvancing_actual_sample'))if flag&bit)
   verdict=GuardResult(not reasons,reasons,dict(body_velocity=abs(body.velocity),body_effort=abs(measured.body_effort),wheel_velocity=abs(wheels.velocity),wheel_effort=abs(measured.wheel_effort)))
   yield measured,verdict,br,wr,values,stamps
