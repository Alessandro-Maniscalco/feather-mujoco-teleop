"""Controlled workers: no owner service, real worker signals, network or GPU."""
from pathlib import Path
import sys,time,threading
from types import SimpleNamespace
import pytest
sys.path[:0]=[str(Path(__file__).resolve().parent),str(Path(__file__).resolve().parents[1]/'candidate/src')]
from arm_worker_recovery import ArmWorkerRecovery
class Worker:
 def __init__(self,alive=True,ready=True):
  self.alive=alive;self.initialized=ready;self.closed=[];self.process=SimpleNamespace(is_alive=lambda:self.alive);self.stop=threading.Event();self.ready=SimpleNamespace(is_set=lambda:self.initialized);self.health=SimpleNamespace(value=1 if ready else 0)
 def close(self):self.closed.append(threading.get_ident());self.alive=False;return {'exit_code':0}
class Supervisor:
 def __init__(self):self.channels={s:SimpleNamespace(grabbed=True,generation=1,release_required=False,latest=object()) for s in ('left','right')};self.fences=[]
 def _brake(self,side,reason,now,invalidate):
  self.fences.append((side,reason,now));c=self.channels[side];c.grabbed=False;c.generation+=1;c.release_required=True;c.latest=None
class Runtime:
 def __init__(self):
  self.workers={'left':Worker(False),'right':Worker()};self.supervisor=Supervisor();self.braked=[];self.body=SimpleNamespace(brake=self.braked.append);self.pending={'left':object(),'right':object()};self.submitted={'left':1,'right':2};self.arm_intents={'left':object(),'right':object()};self.sources={'left':object(),'right':object()};self.events=[]
def wait_active(m,side='left'):
 until=time.monotonic()+1
 while m.phase[side]!='active' and time.monotonic()<until:m.service(time.monotonic_ns());time.sleep(.001)
 assert m.phase[side]=='active',m.history

def test_dead_side_fences_immediately_without_wait_or_peer_change():
 rt=Runtime();entered=threading.Event();release=threading.Event();old=rt.workers['left'];peer=rt.workers['right'];prior=(rt.pending['right'],rt.sources['right'],rt.supervisor.channels['right'].generation)
 def factory(s,g):entered.set();release.wait(1);return Worker()
 m=ArmWorkerRecovery(rt,factory=factory)
 try:
  m.service(100);assert 'left' not in rt.workers and rt.braked==['left'];assert rt.supervisor.channels['left'].release_required and not rt.supervisor.channels['left'].grabbed
  assert rt.workers['right'] is peer and prior==(rt.pending['right'],rt.sources['right'],rt.supervisor.channels['right'].generation)
  assert entered.wait(.5);assert old.closed and old.closed[0]!=threading.get_ident()
  assert len(m.requests['left'].queue)==0 and m.attempts==1
 finally:release.set();assert m.close()['complete']

def test_held_and_premature_regrab_cannot_restore_authority_or_old_identity():
 rt=Runtime();new=Worker();m=ArmWorkerRecovery(rt,factory=lambda s,g:new)
 try:
  old_id=m.identity('left',7);m.service(100);rt.supervisor.channels['left'].grabbed=True;wait_active(m)
  assert rt.workers['left'] is new and not rt.supervisor.channels['left'].grabbed and rt.supervisor.channels['left'].release_required
  assert m.identity('left',7)!=old_id and rt.sources['left'] is None and 'left' not in rt.pending
 finally:m.close()

def test_both_recover_independently_when_left_constructor_stalls():
 rt=Runtime();rt.workers['right'].alive=False;release=threading.Event()
 def factory(s,g):
  if s=='left':release.wait(1)
  return Worker()
 m=ArmWorkerRecovery(rt,factory=factory)
 try:m.service(100);wait_active(m,'right');assert m.phase['left']=='rebuilding'
 finally:release.set();assert m.close()['complete']

def test_initialization_failure_is_closed_and_no_automatic_retry():
 rt=Runtime();failed=Worker(ready=False);failed.health.value=-1;m=ArmWorkerRecovery(rt,factory=lambda s,g:failed)
 try:
  m.service(100);until=time.monotonic()+1
  while m.phase['left']=='rebuilding' and time.monotonic()<until:m.service(time.monotonic_ns());time.sleep(.001)
  assert m.phase['left']=='failed' and failed.closed and m.attempts==1
  for _ in range(10):m.service(time.monotonic_ns())
  assert m.attempts==1 and not rt.supervisor.channels['left'].grabbed
 finally:assert m.close()['complete']

def test_restart_capacity_closes_retired_worker_without_accumulation():
 rt=Runtime();m=ArmWorkerRecovery(rt,factory=lambda s,g:Worker(),max_restarts=1)
 try:
  m.service(1);wait_active(m);old=rt.workers['left'];old.alive=False;m.service(2);until=time.monotonic()+1
  while m.phase['left']=='rebuilding' and time.monotonic()<until:m.service(time.monotonic_ns());time.sleep(.001)
  time.sleep(.01);m.service(3);assert m.phase['left']=='capacity' and old.closed and m.attempts==1 and 'left' not in rt.workers
 finally:assert m.close()['complete']

def test_stop_during_rebuild_closes_unpublished_worker_and_threads():
 rt=Runtime();new=Worker();entered=threading.Event();release=threading.Event()
 def factory(s,g):entered.set();release.wait(1);return new
 m=ArmWorkerRecovery(rt,factory=factory);m.service(1);assert entered.wait(.5);release.set();assert m.close()['complete'];assert new.closed

def test_stuck_constructor_reports_incomplete_shutdown_without_hiding_it():
 rt=Runtime();release=threading.Event();entered=threading.Event()
 def factory(s,g):entered.set();release.wait(1);return Worker()
 m=ArmWorkerRecovery(rt,factory=factory);m.service(1);assert entered.wait(.5)
 try:assert m.close(timeout_s=.01)['complete'] is False
 finally:release.set();m.threads['left'].join(1)

def test_real_mujoco_motion_recovers_only_after_fresh_left_regrab(tmp_path):
 import numpy as np,json,gzip,hashlib
 from fault_probes import Probe
 from teleop_v2.mapping import Pose,matrix_quaternion,GrabMapping
 from teleop_v2.actions import DirectSelectionWitness
 from teleop_v2.workers import Result
 class IK(Worker):
  def __init__(self,side):super().__init__();self.side=side;self.job=None;self.target=None;self.stale=None;self.stale_returned=False;self.last_result=None
  def submit(self,job):self.job=job;return self.alive
  def poll(self):
   if self.job is None:return None
   if self.stale is not None:
    r=self.stale;self.stale=None;self.stale_returned=True;return r
   j=self.job;self.job=None;now=time.monotonic_ns();self.last_result=Result(j.identity,j.deadline_ns,now-2,now-1,dict(accepted=True,target=self.target.tolist(),configuration=p.rt.configuration.identity,model=p.rt.model.identity),None);return self.last_result
 p=Probe();manager=None
 try:
  p.enable();q0=p.rt.body.state.position.copy();left=IK('left');right=IK('right');p.rt.workers={'left':left,'right':right};new=[];rebuild_block=threading.Event();rebuild_entered=threading.Event()
  def factory(side,generation):
   if generation>=2:rebuild_entered.set();rebuild_block.wait(2)
   w=IK(side);w.target=q0[:7].copy();w.stale=left.last_result;new.append(w);return w
  manager=ArmWorkerRecovery(p.rt,factory=factory);original=p.rt._arms;stale_checks=[]
  def arms(now):
   was=bool(new and new[0].stale_returned);manager.service(now);original(now)
   if new and not was and new[0].stale_returned:stale_checks.append(p.rt.arm_intents['left'] is None)
  p.rt._arms=arms;start=time.monotonic();peer_stamp=p.rt.supervisor.stamp('right');observed=[]
  def cycle(i):
   p.fixture.health()
   for side in ('left','right'):
    if not p.rt.supervisor.channels[side].grabbed:continue
    w=p.rt.workers.get(side)
    if w is None:continue
    # Follow measured joints with a bounded lead, so each real target passes the unchanged jump gate.
    ix=slice(0,7) if side=='left' else slice(7,14);target=p.rt.last_observation.arm_position[ix].copy();target[0]+=(1 if side=='left' else -1)*.12;w.target=target
    qpos=p.rt.last_observation.qpos.copy();qpos[p.rt.plant.body_qids[ix]]=target;pose=p.rt.model.wrist_poses(qpos)[side];p.fixture.arm(side,Pose(tuple(pose.translation),matrix_quaternion(pose.rotation)))
   p.cycle();observed.append(dict(i=i,left=p.rt.supervisor.channels['left'].grabbed,right=p.rt.supervisor.channels['right'].grabbed,left_mode=p.rt.body.mode('left'),right_mode=p.rt.body.mode('right'),left_q=p.rt.last_observation.arm_position[:7].tolist(),right_q=p.rt.last_observation.arm_position[7:].tolist()))
  for i in range(12):cycle(i)
  assert left.last_result is not None;left.alive=False
  for i in range(12,20):cycle(i)
  assert new and manager.phase['left']=='active' and not p.rt.supervisor.channels['left'].grabbed
  assert p.rt.supervisor.channels['left'].release_required and p.rt.supervisor.stamp('right')==peer_stamp
  assert p.fixture.state('release',False,'left').accepted;p.fixture.health();assert p.fixture.state('grip',True,'left').accepted
  edge=p.fixture.states[('grip','left')];point=p.rt.last_observation.wrists['left'][0];ack=p.fixture.action('begin_grab','left',presented_frame=p.fixture.shown(),selection=DirectSelectionWitness(edge[1],edge[2],tuple(point)));assert ack.accepted
  p.fixture.mappings['left']=GrabMapping(ack.anchor,Pose(ack.anchor.position,ack.anchor.orientation),tuple(map(tuple,np.eye(3))))
  at=p.rt.last_observation.arm_position[:7].copy()
  for i in range(20,48):cycle(i)
  assert not [e for e in p.rt.events if e.get('kind')=='target_rejection']
  movement=float(np.max(np.abs(p.rt.last_observation.arm_position[:7]-at)));assert movement>=.05,movement
  assert new[0].stale_returned and stale_checks==[True] and p.rt.supervisor.stamp('right')==peer_stamp and all(r['right'] for r in observed) and not p.rt.faults
  assert any(r['right_mode']=='pursuit' for r in observed[12:20]) and time.monotonic()-start<6
  new[0].alive=False;cycle(48);assert rebuild_entered.wait(.5);assert p.fixture.action('stop').accepted;p.cycle();assert p.rt.supervisor.stop_latched and all(p.rt.body.mode(side)!='pursuit' for side in ('left','right'))
  out=tmp_path;path=out/'recovery-motion-originals.jsonl.gz'
  with gzip.open(path,'wt') as f:
   for row in p.intervals:f.write(json.dumps(row)+'\n')
  (out/'recovery-motion.json').write_text(json.dumps(dict(verdict='Pass synthetic recovery components',g1_admission=False,measured_left_recovery_rad=movement,commanded_elapsed_s=time.monotonic()-start,intervals=len(p.intervals),no_faults=True,peer_stamp_unchanged=True,old_result_returned_and_not_admitted=True,Stop_latched_during_blocked_rebuild=True,originals_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),timeline=observed),indent=2)+'\n')
 finally:
  if manager is not None:
   rebuild_block.set();assert manager.close()['complete']
  p.rt.close()

def test_existing_lifetime_capacity_is_atomic_for_two_replacement_spawners(monkeypatch):
 import os
 from teleop_v2 import lifetime
 scope=lifetime.OwnerLifetime.__new__(lifetime.OwnerLifetime);scope.owner_pid=os.getpid();scope.closed=False;scope.token='a'*32;scope.cgroup='/owned';scope.children=[('old',None)]*63;scope.registrations=[];scope._registration_lock=threading.Lock()
 class FakePath:
  def __init__(self,p):pass
  def __truediv__(self,p):return self
  def read_text(self):
   fields=['S',str(scope.owner_pid)]+['0']*18;fields[19]='123';return '101 (fake) '+' '.join(fields)
 monkeypatch.setattr(lifetime,'Path',FakePath);monkeypatch.setattr(lifetime,'os',SimpleNamespace(getpid=lambda:scope.owner_pid,pidfd_open=lambda p:7,close=lambda fd:None));monkeypatch.setattr(lifetime,'_membership',lambda token,pid:(time.sleep(.02) or '/owned'))
 barrier=threading.Barrier(2);results=[]
 def register(pid):
  barrier.wait()
  try:scope.register(SimpleNamespace(pid=pid),'planner-left');results.append('registered')
  except RuntimeError:results.append('capacity')
 ts=[threading.Thread(target=register,args=(p,)) for p in (101,102)]
 for t in ts:t.start()
 for t in ts:t.join(1)
 assert all(not t.is_alive() for t in ts)
 assert sorted(results)==['capacity','registered'] and len(scope.children)==64 and len(scope.registrations)==1

def test_lifetime_close_snapshot_waits_for_inflight_registration(monkeypatch):
 import os
 from teleop_v2 import lifetime
 scope=lifetime.OwnerLifetime.__new__(lifetime.OwnerLifetime);scope.owner_pid=os.getpid();scope.closed=False;scope.token='b'*32;scope.cgroup='/owned';scope.children=[];scope.registrations=[];scope._registration_lock=threading.Lock();scope.output='unused';entered=threading.Event();saved=[]
 class FakePath:
  def __init__(self,p):pass
  def __truediv__(self,p):return self
  def read_text(self):
   fields=['S',str(scope.owner_pid)]+['0']*18;fields[19]='123';return '101 (fake) '+' '.join(fields)
 def membership(token,pid):entered.set();time.sleep(.02);return '/owned'
 monkeypatch.setattr(lifetime,'Path',FakePath);monkeypatch.setattr(lifetime,'os',SimpleNamespace(getpid=lambda:scope.owner_pid,pidfd_open=lambda p:7,close=lambda fd:None));monkeypatch.setattr(lifetime,'_membership',membership);monkeypatch.setattr(lifetime,'_write_once',lambda d,n,v:saved.append(v))
 t=threading.Thread(target=lambda:scope.register(SimpleNamespace(pid=101,exitcode=0),'planner-left'));t.start();assert entered.wait(.5);receipt=scope.close();t.join(1)
 assert not t.is_alive() and receipt['all_registered_children_exited'] and receipt['registered_children'][0]['pid']==101 and len(saved)==1

def test_existing_unavailable_leader_rejection_fences_before_group_death():
 rt=Runtime();rt.workers['left'].alive=True;rt.workers['left'].last_submission_error='owned_worker_unavailable';m=ArmWorkerRecovery(rt,factory=lambda s,g:Worker())
 try:m.service(1);assert not rt.supervisor.channels['left'].grabbed and 'left' not in rt.pending and rt.braked==['left']
 finally:assert m.close()['complete']
