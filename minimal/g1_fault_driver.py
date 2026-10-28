"""Root-only finite fault injections. Importing does not signal or alter control."""
from dataclasses import asdict
from pathlib import Path
import argparse,gzip,hashlib,json,os,re,select,signal,time,queue,threading

def proc_identity(pid,root=Path('/proc')):
 p=Path(root)/str(pid);fields=(p/'stat').read_text().rsplit(')',1)[1].split();groups=[s[3:] for s in (p/'cgroup').read_text().splitlines() if s.startswith('0::')]
 if len(groups)!=1:raise ValueError('exact_unified_owned_cgroup')
 return dict(pid=pid,parent_pid=int(fields[1]),starttime_ticks=int(fields[19]),cgroup=groups[0])

def owned_inventory(runtime,route=None,view=None):
 """Publish existing verified lifetime registrations, no new role discovery."""
 from teleop_v2 import lifetime
 scope=lifetime._current
 if scope is None or scope.closed or scope.owner_pid!=os.getpid():raise ValueError('current_root_owner_scope_required')
 owner=proc_identity(scope.owner_pid);unit=lifetime.unit_name(scope.token)
 if owner['cgroup']!=scope.cgroup:raise ValueError('owner_cgroup_changed')
 aliases={'planner-left':'ik-left','planner-right':'ik-right','renderer':'renderer','native-server':'broker','native-transport':'transport','operator-rgb-view':'operator','operator-rgb-encoder':'encoder'}
 children=[]
 for original in scope.registrations:
  if original['role'] not in aliases:continue
  actual=proc_identity(original['pid'])
  if actual['parent_pid']!=owner['pid'] or actual['cgroup']!=owner['cgroup'] or actual['starttime_ticks']!=original['start_ticks']:raise ValueError('registered_original_child_identity_changed')
  children.append(dict(role=aliases[original['role']],registration=original,**actual))
 return dict(schema='minimal-owned-fault-inventory-v1',at_ns=time.monotonic_ns(),owner=owner,scope_id=scope.token,unit=unit,children=children,configuration=runtime.configuration.identity,model=runtime.model.identity,driver_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())

def validate_owned(inventory,role,identity_reader=proc_identity):
 if inventory.get('schema')!='minimal-owned-fault-inventory-v1':raise ValueError('owned_inventory_schema')
 unit=inventory['unit'];owner=inventory['owner']
 if not re.fullmatch(r'teleop-v2-owner-[0-9a-f]{32}\.service',unit) or Path(owner['cgroup']).name!=unit:raise ValueError('finite_owner_unit')
 if identity_reader(owner['pid'])!=owner:raise ValueError('owner_identity_changed')
 rows=[r for r in inventory['children'] if r['role']==role]
 if len(rows)!=1 or role not in ('renderer','broker','operator','transport','encoder','ik-left','ik-right'):raise ValueError('exact_declared_owned_role')
 expected={k:rows[0][k] for k in ('pid','parent_pid','starttime_ticks','cgroup')};actual=identity_reader(expected['pid'])
 if actual!=expected or actual['parent_pid']!=owner['pid'] or actual['cgroup']!=owner['cgroup'] or actual['pid']==owner['pid']:raise ValueError('child_identity_or_scope_changed')
 return expected

def inject_owned(inventory,role,kind,*,stall_ms=None,identity_reader=proc_identity,pidfd_open=os.pidfd_open,pidfd_send=signal.pidfd_send_signal,close=os.close,sleeper=time.sleep,dead_wait=None):
 if kind not in ('KILL','STOP') or kind=='STOP' and stall_ms not in (5,20,100,500) or kind=='KILL' and stall_ms is not None:raise ValueError('declared_finite_fault')
 if kind=='STOP' and role not in ('ik-left','ik-right'):raise ValueError('scoped_arm_worker_stall_only')
 expected=validate_owned(inventory,role,identity_reader);fd=pidfd_open(expected['pid'])
 try:
  if validate_owned(inventory,role,identity_reader)!=expected:raise ValueError('identity_changed_while_opening_pidfd')
  started=time.monotonic_ns();pidfd_send(fd,signal.SIGKILL if kind=='KILL' else signal.SIGSTOP)
  receipt=dict(schema='minimal-owned-injection-v1',scenario=('death-'+role if kind=='KILL' else 'stall-'+role),role=role,**expected,signal=kind,pidfd_verified=True,owned_service=True,injected_ns=started,owner_unit=inventory['unit'])
  if kind=='STOP':
   try:sleeper(stall_ms/1000)
   finally:pidfd_send(fd,signal.SIGCONT)
   receipt.update(stall_ms=stall_ms,resumed_ns=time.monotonic_ns())
  else:
   wait=dead_wait or (lambda fd:bool(select.select([fd],[],[],2)[0]))
   if not wait(fd):raise ValueError('owned_death_not_observed_within2s')
   receipt['observed_dead_ns']=time.monotonic_ns()
  return receipt
 finally:close(fd)

class FeedbackWithholder:
 """Drop original supervisor motor-feedback deliveries for exactly1s.

 Plant measurements/guards keep running. Original source times are retained;
 restoration never restores a grab, Enable, calibration or any motion authority.
 Root installs this only for an explicitly recorded synthetic fault episode.
 """
 def __init__(self,supervisor,sides=('left',),*,clock=time.monotonic_ns):
  if tuple(sides) not in (('left',),('right',),('left','right')):raise ValueError('explicit_feedback_scope')
  self.supervisor=supervisor;self.sides=tuple(sides);self.clock=clock;self.original=None;self.rows=[];self.overflow=False;self.receipt=None
 def begin(self):
  if self.receipt is not None:raise ValueError('single_feedback_fault')
  self.original=self.supervisor.observe;now=self.clock();self.receipt=dict(schema='original-feedback-withholding-v1',begin_ns=now,deadline_ns=now+1_000_000_000,sides=self.sides,last_delivered={s:asdict(self.supervisor.channels[s].observation) for s in self.sides})
  def observed(observation,now_ns):
   at=self.clock()
   if at>=self.receipt['deadline_ns']:
    self.close();return self.supervisor.observe(observation,now_ns)
   if observation.channel in self.sides:
    row=dict(observed_ns=at,received_ns=now_ns,delivered=False,original=asdict(observation))
    if len(self.rows)>=1200:self.overflow=True;raise RuntimeError('bounded_feedback_originals_exceeded')
    self.rows.append(row);return False
   return self.original(observation,now_ns)
  self.supervisor.observe=observed;return self.receipt
 def close(self):
  if self.original is not None:self.supervisor.observe=self.original;self.original=None
  if self.receipt is not None:self.receipt.setdefault('restored_ns',self.clock())
 def save(self,directory):
  p=Path(directory);p.mkdir(parents=True,exist_ok=False)
  with gzip.open(p/'withheld-originals.jsonl.gz','wt') as f:
   for r in self.rows:f.write(json.dumps(r,separators=(',',':'))+'\n')
  (p/'receipt.json').write_text(json.dumps(dict(self.receipt,withheld=len(self.rows),overflow=self.overflow,restored=self.original is None,originals_sha256=hashlib.sha256((p/'withheld-originals.jsonl.gz').read_bytes()).hexdigest()),indent=2)+'\n')

class FeedbackFaultHook:
 """Opt-in test hook. Construct before affinity while Disabled.

 Disk watch/read/receipt write run only in one bounded precreated watcher.
 Owner poll uses a capacity1 queue, monotonic time and the existing observe
 callable only. Compression and joining run only in close after control ends.
 """
 def __init__(self,runtime,plan_path,plan_sha256):
  raw=Path(plan_path).read_bytes()
  if hashlib.sha256(raw).hexdigest()!=plan_sha256:raise ValueError('exact_feedback_plan_sha')
  plan=json.loads(raw)
  if plan.get('schema')!='minimal-g1-feedback-plan-v1' or plan.get('duration_ns')!=1_000_000_000 or plan.get('side') not in ('left','right'):raise ValueError('exact_single_side_feedback_plan')
  self.trigger=Path(plan['trigger']);self.output=Path(plan['receipt'])
  if not self.trigger.is_absolute() or not self.output.is_absolute() or self.trigger.parent!=self.output.parent:raise ValueError('exact_nominated_browser_directory')
  self.plan_sha256=plan_sha256;self.withholder=FeedbackWithholder(runtime.supervisor,(plan['side'],));self.pending=queue.Queue(maxsize=1);self.receipts=queue.Queue(maxsize=1);self.stop=threading.Event();self.started=False;self.error=None
  self.watcher=threading.Thread(target=self._watch,name='g1-feedback-watch',daemon=True);self.watcher.start()
 def _watch(self):
  try:
   until=time.monotonic()+30;trigger=None
   while not self.stop.wait(.005) and time.monotonic()<until:
    if trigger is None:
     try:raw=self.trigger.read_bytes();value=json.loads(raw)
     except (FileNotFoundError,json.JSONDecodeError):continue
     if value.get('scenario')!='feedback-loss':raise ValueError('exact_feedback_trigger_required')
     trigger=hashlib.sha256(raw).hexdigest();self.pending.put_nowait(trigger)
    try:receipt=self.receipts.get_nowait()
    except queue.Empty:continue
    self.output.parent.mkdir(parents=True,exist_ok=True)
    with self.output.open('x') as f:json.dump(receipt,f)
    return
   if not self.stop.is_set():raise ValueError('bounded_feedback_trigger_timeout')
  except Exception as e:self.error=str(e)
 def poll(self):
  if not self.started:
   try:trigger=self.pending.get_nowait()
   except queue.Empty:return
   self.started=True;receipt=self.withholder.begin();self.receipts.put_nowait(dict(receipt,scenario='feedback-loss',trigger_sha256=trigger,plan_sha256=self.plan_sha256))
  if self.withholder.clock()>=self.withholder.receipt['deadline_ns']:self.withholder.close()
 def close(self):
  self.withholder.close();self.stop.set();self.watcher.join(timeout=1)
  if self.started:self.withholder.save(self.output.parent/'feedback-originals')

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--inventory',type=Path,required=True);p.add_argument('--role',required=True);p.add_argument('--signal',choices=('KILL','STOP'),required=True);p.add_argument('--stall-ms',type=int);p.add_argument('--output',type=Path,required=True);p.add_argument('--trigger',type=Path);p.add_argument('--wait-seconds',type=float,default=20);a=p.parse_args()
 if a.trigger is not None:
  if not 0<a.wait_seconds<=30:raise ValueError('finite_trigger_wait')
  until=time.monotonic()+a.wait_seconds
  while not a.trigger.exists() and time.monotonic()<until:time.sleep(.01)
  trigger=json.loads(a.trigger.read_text());scenario=trigger['scenario'];expected='death-'+a.role if a.signal=='KILL' else 'worker-stall-'+str(a.stall_ms)
  if scenario!=expected and not (scenario=='worker-death' and a.signal=='KILL' and a.role in ('ik-left','ik-right')):raise ValueError('exact_trigger_role_and_fault_required')
 inventory=json.loads(a.inventory.read_text());result=inject_owned(inventory,a.role,a.signal,stall_ms=a.stall_ms);result['inventory_sha256']=hashlib.sha256(a.inventory.read_bytes()).hexdigest()
 with a.output.open('x') as f:json.dump(result,f,indent=2);f.write('\n')
 print(json.dumps(result))
if __name__=='__main__':main()
