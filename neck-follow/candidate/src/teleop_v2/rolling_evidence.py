"""Prospective rolling evidence: closed chunks, durable joins, fail-closed eviction.

This is evidence storage only. It supplies no control or safety authority.
"""
from pathlib import Path
import hashlib,json,os,time,fcntl,stat
from contextlib import contextmanager

STREAMS=('owner','journal','browser')
RAW_CAP=512*1024**2
SUMMARY_CAP=64*1024**2
RETENTION_NS=60_000_000_000
COUNTER_KEYS=('owner_feedback_trace_failures','owner_event_drops','owner_history_drops','gateway_feedback_trace_failures','owner_record_drops','journal_record_drops','journal_source_health_faults','browser_history_drops','browser_drain_failures','validator_failures')
LIMITS=dict(owner=384*1024**2,journal=64*1024**2,browser=64*1024**2)

def atomic(path,value):
 path=Path(path);tmp=path.with_name(path.name+'.tmp')
 data=(json.dumps(value,separators=(',',':'),allow_nan=False)+'\n').encode()
 with tmp.open('wb') as f:f.write(data);f.flush();os.fsync(f.fileno())
 os.replace(tmp,path)
 fd=os.open(path.parent,os.O_RDONLY|os.O_DIRECTORY)
 try:os.fsync(fd)
 finally:os.close(fd)

def sha(path):
 h=hashlib.sha256()
 with Path(path).open('rb') as f:
  while b:=f.read(1024*1024):h.update(b)
 return h.hexdigest()

def load(path):return json.loads(Path(path).read_text())

@contextmanager
def retention_lock(root):
 # Evidence processes only: freeze and unlink have one ordering point.
 with (Path(root)/'retention.lock').open('a+b') as lock:
  fcntl.flock(lock.fileno(),fcntl.LOCK_EX)
  try:yield
  finally:fcntl.flock(lock.fileno(),fcntl.LOCK_UN)

def freeze(root,reason):
 root=Path(root);root.mkdir(parents=True,exist_ok=True)
 with retention_lock(root):
  # First failure wins; no later eviction can cross this durable marker.
  try:
   fd=os.open(root/'failure.json',os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
  except FileExistsError:return
  with os.fdopen(fd,'w') as f:
   json.dump(dict(schema='rolling-evidence-failure-v1',reason=str(reason),original_ns=time.monotonic_ns()),f);f.flush();os.fsync(f.fileno())
  fd=os.open(root,os.O_RDONLY|os.O_DIRECTORY)
  try:os.fsync(fd)
  finally:os.close(fd)

class Feed:
 def __init__(self,directory,root,stream):
  if stream not in STREAMS:raise ValueError('rolling_stream')
  self.directory=Path(directory);self.root=Path(root);self.stream=stream
  self.root.mkdir(parents=True,exist_ok=True);self.meta=self.root/stream;self.meta.mkdir(exist_ok=True)
  if list(self.meta.glob('[0-9]*.json')):raise ValueError('rolling_restart_requires_new_run')
  self.metadata_bytes=0
  self.started=time.monotonic_ns();self.last_touch=0;self.last_guard=0;self.index=0;self.evicted=0
  self.touch()
 def guard(self):
  now=time.monotonic_ns()
  if now-self.last_guard<100_000_000:return
  self.last_guard=now
  if (self.root/'failure.json').exists():raise RuntimeError('rolling_evidence_frozen')
  heartbeat=self.root/'validator.json'
  present=heartbeat.exists();observed=load(heartbeat)['original_ns'] if present else self.started
  if now-observed>(10_000_000_000 if present else 20_000_000_000):
   freeze(self.root,'independent_validator_stalled');raise RuntimeError('independent_validator_stalled')
  p=self.meta/'evicted.json'
  if p.exists():self.evicted=load(p)['bytes']
  self.touch()
 def touch(self):
  now=time.monotonic_ns()
  if now-self.last_touch>=1_000_000_000:
   atomic(self.meta/'state.json',dict(schema='rolling-producer-state-v1',original_ns=now,closed=False));self.last_touch=now
 def quota(self,quota):
  self.guard();return quota+self.evicted
 def commit(self,row):
  self.guard();row=dict(row,index=self.index,stream=self.stream,closed_ns=time.monotonic_ns())
  size=len(json.dumps(row,separators=(',',':')).encode())+1
  if self.metadata_bytes+size>SUMMARY_CAP//3:
   freeze(self.root,'rolling_chunk_manifest_bound');raise RuntimeError('rolling_chunk_manifest_bound')
  atomic(self.meta/(f'{self.index:06d}.json'),row);self.index+=1;self.metadata_bytes+=size
 def close(self,error=None):
  atomic(self.meta/'state.json',dict(schema='rolling-producer-state-v1',original_ns=time.monotonic_ns(),closed=True,error=error,chunks=self.index))

def chunks(root,stream,index=0):
 p=Path(root)/stream
 while (p/f'{index:06d}.json').exists():
  row=load(p/f'{index:06d}.json')
  if row.get('index')!=index or row.get('stream')!=stream:raise ValueError('rolling_chunk_sequence')
  yield row;index+=1

def checked_path(directory,row):
 name=row['name'];root=Path(directory).resolve();p=root/name
 if Path(name).name!=name or p.is_symlink() or p.resolve().parent!=root:raise ValueError('rolling_chunk_path')
 size=row.get('stored_bytes',row.get('bytes'))
 expected=row.get('file_sha256',row.get('sha256'))
 if type(size)is not int or size<0 or p.stat().st_size!=size or sha(p)!=expected:raise ValueError('rolling_chunk_integrity')
 return p

def metadata_bytes(root):
 """Sample metadata once; a renamed producer temporary is charged again."""
 root=Path(root);total=0
 for path in root.rglob('*'):
  try:info=path.stat()
  except FileNotFoundError:
   # Feed.touch/close and commit atomically install only these producer files.
   # Charge the destination even if counted before; missing never becomes zero.
   index=path.name[:-9] if path.name.endswith('.json.tmp') else ''
   chunk=index.isascii() and index.isdigit() and f'{int(index):06d}'==index
   if (path.parent.parent!=root or path.parent.name not in STREAMS or
       not (path.name=='state.json.tmp' or chunk)):raise
   info=path.with_name(path.name[:-4]).stat()
   if not stat.S_ISREG(info.st_mode):raise ValueError('rolling_metadata_replacement_not_file')
  if stat.S_ISREG(info.st_mode):total+=info.st_size
 return total

class JoinedEvidence:
 """One durable validation frontier; unchecked chunks are never eligible."""
 def __init__(self,root,directories,binding):
  self.root=Path(root);self.root.mkdir(parents=True,exist_ok=True)
  self.directories={s:Path(directories[s]) for s in STREAMS};self.binding=binding
  self.validated={s:[] for s in STREAMS};self.evicted={s:0 for s in STREAMS};self.indices={s:0 for s in STREAMS}
  self.sequence=0;self.previous=None;self.last_window=-1;self.quality_ns=None;self.chunk_hashes={s:hashlib.sha256() for s in STREAMS}
  if (self.root/'checkpoint.json').exists():raise ValueError('rolling_restart_requires_new_run')
  self.heartbeat()
 def heartbeat(self):
  if (self.root/'failure.json').exists():raise RuntimeError('rolling_evidence_frozen')
  atomic(self.root/'validator.json',dict(schema='rolling-validator-v1',original_ns=time.monotonic_ns()))
 def accept(self,stream,row):
  if stream not in STREAMS or row['index']!=self.indices[stream]:raise ValueError('rolling_validation_sequence')
  if type(row.get('closed_ns'))is not int or row['closed_ns']<0:raise ValueError('typed_rolling_closed_time_required')
  checked_path(self.directories[stream],row)
  self.chunk_hashes[stream].update(json.dumps(row,sort_keys=True,separators=(',',':')).encode()+b'\n')
  self.validated[stream].append(row);self.indices[stream]+=1
 def checkpoint(self,counts,windows,critical=None,quality_ns=None,observer_counters=None,counter_frontier_ns=None):
  self.heartbeat()
  if set(counts)!=set(STREAMS) or any(type(v)is not int or v<0 for v in counts.values()):raise ValueError('typed_rolling_counts_required')
  if type(observer_counters)is not dict or set(observer_counters)!=set(COUNTER_KEYS) or any(type(v)is not int or v!=0 for v in observer_counters.values()):raise ValueError('typed_zero_observer_counters_required')
  if not all(self.validated.values()):return False
  for row in windows:
   if type(row.get('index'))is not int or row['index']!=self.last_window+1 or type(row.get('checks'))is not dict or not row['checks'] or any(type(x)is not bool or not x for x in row['checks'].values()):raise ValueError('failed_or_malformed_online_window')
   self.last_window=row['index']
  if quality_ns is not None:
   if type(quality_ns)is not int or quality_ns<0 or (self.quality_ns is not None and quality_ns<self.quality_ns):raise ValueError('typed_monotone_quality_frontier_required')
   self.quality_ns=quality_ns
  frontier=min(rows[-1]['closed_ns'] for rows in self.validated.values())
  report=dict(schema='rolling-joined-checkpoint-v1',sequence=self.sequence,previous_sha256=self.previous,binding=self.binding,
   original_ns=time.monotonic_ns(),joined_ns=frontier,quality_ns=self.quality_ns,counter_frontier_ns=counter_frontier_ns,observer_counters=observer_counters,retention_ns=RETENTION_NS,counts=counts,windows=windows,
   critical=critical or [],validated={s:self.indices[s] for s in STREAMS},chunks_sha256={s:self.chunk_hashes[s].hexdigest() for s in STREAMS},last_window=self.last_window,
   limitation='Evicted raw bytes cannot be replayed or checked against a revised validator.')
  metadata=metadata_bytes(self.root)
  if metadata+len(json.dumps(report,separators=(',',':')).encode())+1024>min(SUMMARY_CAP,53*1024**2):
   freeze(self.root,'durable_summary_bound_exhausted');raise RuntimeError('durable_summary_bound_exhausted')
  target=self.root/(f'checkpoint-{self.sequence:06d}.json');atomic(target,report);self.previous=sha(target)
  atomic(self.root/'checkpoint.json',dict(file=target.name,sha256=self.previous,sequence=self.sequence))
  self.sequence+=1
  # The fsynced report above covers all three streams before any unlink.
  with retention_lock(self.root):
   if (self.root/'failure.json').exists():raise RuntimeError('rolling_evidence_frozen')
   for stream,rows in self.validated.items():
    keep=[]
    for row in rows:
     if self.quality_ns is not None and type(counter_frontier_ns)is int and row['closed_ns']<min(frontier,self.quality_ns,counter_frontier_ns)-RETENTION_NS:
      p=checked_path(self.directories[stream],row);self.evicted[stream]+=p.stat().st_size;p.unlink()
     else:keep.append(row)
    self.validated[stream]=keep
    atomic(self.root/stream/'evicted.json',dict(bytes=self.evicted[stream]))
  metadata=metadata_bytes(self.root)
  if metadata>SUMMARY_CAP:freeze(self.root,'durable_summary_bound_exhausted');raise RuntimeError('durable_summary_bound_exhausted')
  return True


def read_summary(root,expected_binding):
 """Audit durable checkpoint schema/chain; this never reconstructs evicted raw."""
 root=Path(root)
 if (root/'failure.json').exists():raise ValueError('frozen_rolling_evidence')
 terminal=load(root/'close.json')
 if terminal.get('schema')!='rolling-evidence-close-v1' or terminal.get('complete') is not True:raise ValueError('incomplete_rolling_evidence')
 terminal_counters=terminal.get('observer_counters')
 if type(terminal_counters)is not dict or set(terminal_counters)!=set(COUNTER_KEYS) or any(type(v)is not int or v!=0 for v in terminal_counters.values()):raise ValueError('typed_zero_observer_counters_required')
 previous=None;counts={s:0 for s in STREAMS};window=-1;index=0;validated_counts={s:0 for s in STREAMS};chunk_hashes={s:hashlib.sha256() for s in STREAMS}
 head=load(root/'checkpoint.json')
 if type(head.get('sequence'))is not int or head['sequence']<0:raise ValueError('rolling_checkpoint_head')
 for index in range(head['sequence']+1):
  path=root/(f'checkpoint-{index:06d}.json');row=load(path)
  if row.get('schema')!='rolling-joined-checkpoint-v1' or row.get('sequence')!=index or row.get('previous_sha256')!=previous or row.get('binding')!=expected_binding or row.get('retention_ns')!=RETENTION_NS:raise ValueError('rolling_checkpoint_binding')
  current=row.get('counts')
  if type(current)is not dict or set(current)!=set(STREAMS) or any(type(v)is not int or v<counts[s] for s,v in current.items()):raise ValueError('typed_rolling_counts_required')
  counter_frontier=row.get('counter_frontier_ns')
  if type(counter_frontier)is not int or counter_frontier<0:raise ValueError('original_counter_coverage_required')
  counters=row.get('observer_counters')
  if type(counters)is not dict or set(counters)!=set(COUNTER_KEYS) or any(type(v)is not int or v!=0 for v in counters.values()):raise ValueError('typed_zero_observer_counters_required')
  validated=row.get('validated')
  if type(validated)is not dict or set(validated)!=set(STREAMS) or any(type(v)is not int or v<1 for v in validated.values()):raise ValueError('typed_rolling_frontiers_required')
  for stream in STREAMS:
   if validated[stream]<validated_counts[stream]:raise ValueError('rolling_frontier_regressed')
   for chunk in chunks(root,stream,validated_counts[stream]):
    if chunk['index']>=validated[stream]:break
    chunk_hashes[stream].update(json.dumps(chunk,sort_keys=True,separators=(',',':')).encode()+b'\n');validated_counts[stream]+=1
   if validated_counts[stream]!=validated[stream] or row.get('chunks_sha256',{}).get(stream)!=chunk_hashes[stream].hexdigest():raise ValueError('rolling_chunk_checkpoint_binding')
  if type(row.get('windows'))is not list:raise ValueError('typed_rolling_windows_required')
  for report in row['windows']:
   checks=report.get('checks')
   if type(report.get('index'))is not int or report['index']!=window+1 or type(checks)is not dict or not checks or any(type(v)is not bool or not v for v in checks.values()):raise ValueError('failed_or_malformed_online_window')
   window=report['index']
  if row.get('last_window')!=window:raise ValueError('rolling_window_frontier')
  counts=current;previous=sha(path)
 if sorted(p.name for p in root.glob('checkpoint-[0-9]*.json'))!=[f'checkpoint-{i:06d}.json' for i in range(index+1)]:raise ValueError('rolling_checkpoint_inventory')
 if head!=dict(file=f'checkpoint-{index:06d}.json',sha256=previous,sequence=index) or terminal.get('checkpoint')!=head:raise ValueError('rolling_terminal_checkpoint_binding')
 if terminal.get('chunks')!=validated_counts:raise ValueError('rolling_terminal_inventory_binding')
 return dict(complete=True,counts=counts,windows=window+1,binding=expected_binding,checkpoint=head,limitation='Evicted raw bytes cannot be replayed or rechecked with a revised validator.')
