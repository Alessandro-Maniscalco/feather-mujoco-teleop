"""Isolated batched original-journal archive; no control authority.

Rings retain every unacknowledged original until the archive fsync completes.
Only this process accesses segment files. Terminal receipts stay bounded.
"""
from pathlib import Path
import hashlib,json,multiprocessing as mp,os,pickle,shutil,struct,time,zlib,threading
from collections import deque,defaultdict
from contextlib import contextmanager
from queue import Empty,Full
from .journal_ring import JournalRing
from .stream_recording import _SegmentSink,_open_segment
from teleop_v2.shared_slot import AtomicValue,SharedFlag
from teleop_v2.lifetime import register_owned_child
BLOCK=struct.Struct('<4sIQIII')

class _ArchivePhases:
 """Process-local diagnostic only; never an ACK, health or loss input."""
 RECENT=64;SLOW=16;ACTIVE=8;BYTE_BOUND=65536;SLOW_NS=10_000_000
 PHASES={"stream_read_write_sweep","durable_combined","sync_and_ack_combined","close_segment_combined","finish_rename_directory_sync","feed_commit_combined","encoder_flush_write","stream_flush_fsync"}
 def __init__(self):
  self.recent=deque(maxlen=self.RECENT);self.slow=deque(maxlen=self.SLOW)
  self.active=[];self.serial=0;self.unavailable=0
 @staticmethod
 def stamp():
  try:
   value=(time.monotonic_ns(),time.thread_time_ns(),time.process_time_ns())
   return value if all(type(x)is int and 0<=x<1<<63 for x in value)else None
  except Exception:return None
 @staticmethod
 def prefix(reader):
  try:
   value=None if reader is None else dict(reader())
   return value if type(value)is dict and set(value)=={"committed","durably_archived","pending","archived_records"}and all(type(x)is int and 0<=x<1<<63 for x in value.values())else None
  except Exception:return None
 def begin(self,name,stream,prefix):
  if name not in self.PHASES or (stream is not None and(type(stream)is not int or not 1<=stream<=4096))or self.serial>=(1<<63)-1:raise ValueError('archive_observation_fields')
  if len(self.active)>=self.ACTIVE:raise ValueError('archive_observation_depth')
  if self.active and stream is None:stream,prefix=self.active[-1]['stream'],self.active[-1]['reader']
  self.serial+=1
  token=dict(ordinal=self.serial,phase=name,stream=stream,start=self.stamp(),before=self.prefix(prefix),reader=prefix)
  self.active.append(token);return token
 def end(self,token,error):
  end=self.stamp();self.active.remove(token);start=token['start']
  valid=(type(start)is tuple and type(end)is tuple and len(start)==len(end)==3
   and all(type(x)is int and 0<=x<1<<63 for x in start+end)and all(b>=a for a,b in zip(start,end)))
  if not valid:self.unavailable+=1
  row=dict(ordinal=token['ordinal'],phase=token['phase'],stream=token['stream'],
   started_ns=None if start is None else start[0],finished_ns=None if end is None else end[0],
   wall_ns=end[0]-start[0]if valid else None,thread_cpu_ns=end[1]-start[1]if valid else None,
   process_cpu_ns=end[2]-start[2]if valid else None,error=error,
   prefix_before=token['before'],prefix_after=self.prefix(token['reader']))
  self.recent.append(row)
  if valid and row['wall_ns']>=self.SLOW_NS:self.slow.append(row)
 def snapshot(self):
  result=dict(schema='rolling-journal-phases-v1',bounds=dict(recent=self.RECENT,slow=self.SLOW,active=self.ACTIVE,
   encoded_bytes=self.BYTE_BOUND,slow_threshold_ns=self.SLOW_NS),observations=self.serial,unavailable=self.unavailable,
   recent=list(self.recent),slow=list(self.slow),active=[dict(ordinal=t['ordinal'],phase=t['phase'],stream=t['stream'],
    started_ns=None if t['start']is None else t['start'][0],prefix_before=t['before'])for t in self.active])
  if len(json.dumps(result,separators=(',',':'),allow_nan=False).encode())>self.BYTE_BOUND:return None
  return result


@contextmanager
def _phase(observations,name,stream=None,prefix=None):
 token=None
 if observations is not None:
  try:token=observations.begin(name,stream,prefix)
  except Exception:pass
 error=False
 try:yield
 except BaseException:
  error=True;raise
 finally:
  if token is not None:
   try:observations.end(token,error)
   except Exception:pass


def _phase_snapshot(observations):
 try:return observations.snapshot()if observations is not None else None
 except Exception:return None


class Segments:
 def __init__(self,directory,quota,segment_bytes,min_free,compression='raw',rolling_root=None):
  if compression not in ('raw','xz'):raise ValueError('journal_compression')
  self.root=Path(directory);self.quota=quota;self.limit=segment_bytes;self.min_free=min_free;self.compression=compression
  from .rolling_evidence import Feed
  self.feed=Feed(directory,rolling_root,'journal') if rolling_root else None;self.segment_started=time.monotonic_ns();self.catalog={};self.counter_snapshot=None
  try:self.observations=_ArchivePhases()if self.feed else None
  except Exception:self.observations=None
  self.file=None;self.size=self.total=0;self.digest=None;self.segments=[];self.dirty=False
  self.sink=None;self.failed=False;self.peak_segment_staging_bytes=0;self.durable_members=0
 def write(self,stream,sequence,raw,crc):
  if self.feed:
   self.feed.guard()
   if time.monotonic_ns()-self.segment_started>=2_000_000_000:self.close_segment()
  if self.compression=='raw':
   compressed=zlib.compress(raw,1);block=BLOCK.pack(b'TV2J',stream,sequence,len(raw),len(compressed),crc)+compressed
   if self.total+len(block)>self.quota or shutil.disk_usage(self.root).free<self.min_free:raise RuntimeError('journal_storage_exhausted')
   if self.file is None or self.size+len(block)>self.limit:
    self.close_segment();name=f'{len(self.segments):06d}.tv2j';self.file=(self.root/name).open('xb');self.digest=hashlib.sha256();self.size=0
   self.file.write(block);self.digest.update(block);self.size+=len(block);self.total+=len(block);self.dirty=True
   return
  try:
   if shutil.disk_usage(self.root).free<self.min_free:raise RuntimeError('journal_storage_exhausted')
   compressed=zlib.compress(raw,0);block=BLOCK.pack(b'TV2J',stream,sequence,len(raw),len(compressed),crc)+compressed
   if self.sink is None or self.size+len(block)>self.limit:
    self.close_segment();self.sink=_SegmentSink(self.root,len(self.segments),'xz',suffix='.tv2j',**({'phase_observer':lambda name:_phase(self.observations,name)}if self.observations is not None else{}));self.size=0
   self.total+=self.sink.write_block(block,self.feed.quota(self.quota) if self.feed else self.quota,self.total);self.sink.add_record(sequence,stream,raw,block)
   self.size+=len(block);self.dirty=True;self.peak_segment_staging_bytes=max(self.peak_segment_staging_bytes,self.sink.stored_bytes)
  except BaseException:
   self.failed=True;raise
 def durable(self):
  with _phase(self.observations,"durable_combined"):
   if self.compression=='raw':
    if self.file is not None and self.dirty:self.file.flush();os.fsync(self.file.fileno());self.dirty=False
   elif self.sink is not None and self.dirty:
    try:
     if shutil.disk_usage(self.root).free<self.min_free:raise RuntimeError('journal_storage_exhausted')
     self.total+=self.sink.durable(self.feed.quota(self.quota) if self.feed else self.quota,self.total);self.durable_members+=1;self.dirty=False
     self.peak_segment_staging_bytes=max(self.peak_segment_staging_bytes,self.sink.stored_bytes)
    except BaseException:
     self.failed=True;raise
 def close_segment(self):
  with _phase(self.observations,"close_segment_combined"):
   if self.compression=='xz':
    if self.sink is None:return
    if self.failed:self.sink.abort();self.sink=None;return
    try:
     self.durable()
     with _phase(self.observations,"finish_rename_directory_sync"):
      self.total+=self.sink.finish(self.feed.quota(self.quota) if self.feed else self.quota,self.total);row=self.sink.manifest()
     self.segments.append(dict(name=row['name'],bytes=row['stored_bytes'],sha256=row['file_sha256'],
      records=row['records'],record_bytes=row['raw_bytes'],record_sha256=row['record_sha256'],
      payload_sha256=row['payload_sha256'],members=self.sink.members))
     if self.feed:
      with _phase(self.observations,"feed_commit_combined"):
       self.feed.commit(dict(self.segments[-1],streams={str(k):v['label'] for k,v in self.catalog.items()},**self.counter_snapshot()))
     self.segment_started=time.monotonic_ns()
     self.sink=None
    except BaseException:
     self.failed=True;self.sink.abort();self.sink=None;raise
    return
   if self.file is None:return
   self.durable();self.file.close();self.file=None
   self.segments.append(dict(name=f'{len(self.segments):06d}.tv2j',bytes=self.size,sha256=self.digest.hexdigest()))
 def close(self):self.close_segment()

def _run(registrations,stop,state,heartbeat,total,directory,quota,segment_bytes,min_free,flush_period,write_delay,compression='raw',rolling_root=None):
 cpu_started=time.thread_time_ns();root=Path(directory);writer=Segments(root,quota,segment_bytes,min_free,compression,rolling_root);active={};ledgers={};error=None;failure=None;phase_failure=None;phase_failed_before_cleanup=False;last_sync=time.monotonic();state.value=1
 def counter_snapshot():
  observed=time.monotonic_ns();values={}
  for sid,ledger in ledgers.items():
   if sid in active:
    ring=active[sid]['ring'];values[str(sid)]=dict(dropped=ring.load(24),health_fault=ring.load(80),feedback_trace_failures=ring.load(184))
   else:values[str(sid)]=dict(dropped=ledger['source_journal_dropped'],health_fault=ledger['source_health_fault'],feedback_trace_failures=ledger['source_feedback_trace_failures'])
  return dict(counter_observed_ns=observed,producer_counters=values)
 writer.counter_snapshot=counter_snapshot
 def sync_prefix():
  nonlocal last_sync
  with _phase(writer.observations,"sync_and_ack_combined"):
   writer.durable();last_sync=time.monotonic()
   # Copying never releases a slot. Only the fsynced per-stream prefix does.
   for entry in active.values():
    if entry['pending']:entry['ring'].acknowledge_durable(entry['pending']);entry['pending']=0
 try:
  while True:
   heartbeat.value=time.monotonic_ns()
   if writer.feed:writer.feed.guard()
   for _ in range(32):
    try:stream,label,ring=registrations.get_nowait()
    except Empty:break
    if type(stream)is not int or not 1<=stream<=4096 or stream in ledgers or type(label)is not str or not 1<=len(label)<=128 or type(ring)is not JournalRing:raise ValueError('journal_registration')
    ledgers[stream]=dict(label=label,records=0,raw_bytes=0,digest=hashlib.sha256(),complete=False)
    active[stream]=dict(ring=ring,pending=0);ring.activate_archive();writer.catalog=ledgers
   force_sync=False
   for stream,entry in list(active.items()):
    def original_prefix():
     ring=entry['ring']
     return dict(committed=ring.load(0),durably_archived=ring.load(8),pending=entry['pending'],archived_records=ledgers[stream]['records'])
    with _phase(writer.observations,"stream_read_write_sweep",stream,original_prefix):
     ring=entry['ring'];ledger=ledgers[stream]
     if writer.feed and (ring.load(24) or ring.load(80)):raise ValueError('journal_original_observer_loss')
     for sequence,raw,crc in ring.read_batch(min(64,ring.capacity)):
      if sequence!=ledger['records']+1:raise ValueError('journal_archive_sequence')
      if write_delay:time.sleep(write_delay)
      writer.write(stream,sequence,raw,crc);entry['pending']=sequence
      ledger['digest'].update(struct.pack('<QI',sequence,len(raw))+raw);ledger['records']+=1;ledger['raw_bytes']+=4+len(raw)
     # Reclaim written prefixes before a busy producer consumes the remaining
     # slots; do not hold them for the periodic timer or the other stream batches.
     # Each stream still receives at most64 records per sweep.
     if entry['pending'] and ring.load(0)-ring.load(8)>=max(1,ring.capacity//2):sync_prefix()
     force_sync=force_sync or bool(ring.load(40))or stop.is_set()
   now=time.monotonic()
   if force_sync or now-last_sync>=flush_period:
    sync_prefix()
    for stream,entry in list(active.items()):
     ring=entry['ring'];ledger=ledgers[stream]
     if (ring.load(40)or stop.is_set())and ring.load(0)==ring.load(8):
      ring.store(32,ledger['raw_bytes']);ring.memory.buf[96:128]=ledger['digest'].digest();ring.store(16,4)
      ledger['complete']=bool(ring.load(40))and ring.load(24)==0 and ring.load(80)==0
      ledger['source_journal_dropped']=ring.load(24);ledger['source_health_fault']=ring.load(80);ledger['source_feedback_trace_failures']=ring.load(184)
      ring.close();del active[stream]
   total.value=writer.total
   if stop.is_set()and not active:break
   time.sleep(.001)
 except BaseException as exc:
  error=type(exc).__name__+':'+str(exc);state.value=3
  if 'stream'in locals()and stream in active:failure=dict(stream=stream,label=ledgers[stream]['label'],counters=active[stream]['ring'].counters())
  phase_failed_before_cleanup=True;phase_failure=_phase_snapshot(writer.observations)
  for entry in active.values():entry['ring'].store(16,3)
 finally:
  try:writer.close()
  except BaseException as exc:error=error or repr(exc)
  manifest=dict(schema='original-journal-archive-v1',archive_pid=os.getpid(),error=error,failure=failure,bytes=writer.total,segments=writer.segments,
   configuration=dict(quota_bytes=quota,segment_bytes=segment_bytes,min_free_bytes=min_free,flush_period_s=flush_period,write_delay_s=write_delay),
   streams={str(k):dict(label=v['label'],records=v['records'],raw_bytes=v['raw_bytes'],sha256=v['digest'].hexdigest(),complete=v['complete'],source_journal_dropped=v.get('source_journal_dropped'),source_health_fault=v.get('source_health_fault'))for k,v in ledgers.items()})
  if writer.feed:
   manifest['phase_observations']=phase_failure if phase_failed_before_cleanup else _phase_snapshot(writer.observations)
   manifest['phase_observation_scope']='first_archive_failure_before_cleanup'if phase_failed_before_cleanup else'terminal_after_cleanup'
  if compression=='xz':
   manifest['configuration'].update(compression='xz',envelope_zlib_level=0)
   manifest.update(durable_members=writer.durable_members,peak_segment_staging_bytes=writer.peak_segment_staging_bytes,
    writer_thread_cpu_ns=time.thread_time_ns()-cpu_started,partial_segments=sorted(p.name for p in root.glob('*.partial')))
  (root/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
  for entry in active.values():entry['ring'].close()
  if writer.feed:writer.feed.close(error)
  state.value=4 if error is None else 3
  registrations.close()

class JournalArchive:
 def __init__(self,directory,*,quota_bytes=6*1024**3,segment_bytes=64*1024**2,min_free_bytes=8*1024**3,flush_period_s=.1,write_delay_s=0,threadless_registration=False,ring_capacity=64,compression='raw',rolling_root=None):
  if type(compression)is not str or compression not in ('raw','xz'):raise ValueError('journal_compression')
  if rolling_root and compression!='xz':raise ValueError('rolling_xz_required')
  self.compression=compression;self.rolling_root=rolling_root
  if type(threadless_registration)is not bool:raise ValueError('explicit_journal_registration_backend_required')
  if type(ring_capacity)is not int or ring_capacity not in(64,256,512) or (ring_capacity==512 and not rolling_root):raise ValueError('qualified_journal_ring_capacity_required')
  self.ring_capacity=ring_capacity
  if any(type(v)is not int or v<=0 for v in(quota_bytes,segment_bytes))or type(min_free_bytes)is not int or min_free_bytes<0 or not 0<flush_period_s<=1 or not 0<=write_delay_s<=1:raise ValueError('bounded_journal_archive_configuration')
  self.root=Path(directory).resolve();self.root.mkdir(mode=0o700,exist_ok=False);ctx=mp.get_context('spawn')
  from .shared_frame_fifo import SharedFrameFifo
  self.queue=SharedFrameFifo(32)if threadless_registration else ctx.Queue(maxsize=32)
  self.stop=SharedFlag();self.state=AtomicValue();self.heartbeat=AtomicValue();self.total=AtomicValue();self.rings={};self.closed=False
  self.process=ctx.Process(target=_run,args=(self.queue,self.stop,self.state,self.heartbeat,self.total,str(self.root),quota_bytes,segment_bytes,min_free_bytes,flush_period_s,write_delay_s,compression,rolling_root),name='teleop-journal-archive',daemon=True)
  self.registration_lock=threading.Lock();self.catalog=();self.terminals={};self.releases=deque()
  self.owner=(os.getpid(),threading.get_ident())
  self.process.start();register_owned_child(self.process,'journal-archive')
  until=time.monotonic()+5
  while self.state.value==0 and self.process.is_alive()and time.monotonic()<until:time.sleep(.001)
  if self.state.value!=1:self.close();raise RuntimeError('journal_archive_startup')
 def register(self,label,capacity=64,max_payload=8192):
  with self.registration_lock:return self._register(label,capacity,max_payload)
 def _register(self,label,capacity,max_payload):
  if self.closed or len(self.rings)>=4096:raise RuntimeError('journal_registration_capacity')
  if type(label)is not str or not 1<=len(label.encode('utf8'))<=128:raise ValueError('bounded_original_journal_label_required')
  ring=JournalRing(capacity,max_payload);stream=len(self.rings)+1
  try:
   self.queue.put_nowait((stream,label,ring));self.rings[stream]=ring;until=time.monotonic()+3
   while ring.load(16)==0 and self.process.is_alive()and time.monotonic()<until:time.sleep(.001)
   if ring.load(16)!=1:raise RuntimeError('journal_registration_failed')
   self.catalog=tuple(r for r in self.rings.values()if not r.closed)
  except BaseException:
   ring.close();raise
  return stream,ring
 def healthy(self):
  self.poll_releases()
  heartbeat=self.heartbeat.value;observed=time.monotonic_ns()
  return (not self.closed and self.process.exitcode is None and self.state.value==1
          and 0<=observed-heartbeat<=1_000_000_000
          and all(r.closed or r.load(24)==0 and r.load(80)==0 and r.load(16)in(1,4)for r in self.catalog))
 def release_stream(self,stream):
  # A data rebuild thread may retire an already sealed journal. Only the
  # owner reclaims mappings, so health reads cannot race with an unmap.
  if stream not in self.terminals:raise RuntimeError('journal_terminal_receipt_required')
  self.releases.append(stream)
 def poll_releases(self):
  if(os.getpid(),threading.get_ident())!=self.owner:raise RuntimeError('journal_archive_owner_poll_required')
  for _ in range(16):
   try:stream=self.releases.popleft()
   except IndexError:break
   ring=self.rings[stream]
   if not ring.closed and self.terminals[stream]['complete']:ring.close()
 def seal(self,stream,*,source_quiescent):
  if self.closed:raise RuntimeError('closed_journal_archive')
  if source_quiescent is not True:raise RuntimeError('original_journal_source_quiescence_required')
  if stream in self.terminals:return self.terminals[stream]
  ring=self.rings[stream];ring.request_end();until=time.monotonic()+2
  while ring.load(16)==1 and self.process.is_alive()and time.monotonic()<until:time.sleep(.001)
  counters=ring.counters();complete=counters['state']==4 and counters['committed']==counters['durably_archived']and counters['dropped']==0 and ring.load(80)==0
  result=dict(schema='streamed-original-journal-v1',archive=str(self.root),stream=stream,records=counters['committed'],bytes=ring.load(32),sha256=bytes(ring.memory.buf[96:128]).hex(),complete=complete,counters=counters,queue_capacity=ring.capacity,maximum_record_bytes=ring.max_payload)
  self.terminals[stream]=result;return result
 def close(self):
  if self.closed:return
  self.closed=True;self.stop.set();self.process.join(2);forced=self.process.is_alive()
  if forced:self.process.kill();self.process.join(1)
  receipt=dict(exit_code=self.process.exitcode,forced=forced,state=self.state.value,bytes=self.total.value)
  manifest=self.root/'manifest.json'
  receipt['manifest_sha256']=hashlib.sha256(manifest.read_bytes()).hexdigest()if manifest.is_file()else None
  receipt['error']=json.loads(manifest.read_text()).get('error')if manifest.is_file()else 'journal_manifest_missing'
  self.queue.cancel_join_thread();self.queue.close()
  for ring in self.rings.values():ring.close()
  # RawValue-backed flags/counters have normal object lifetime, not a close
  # API. Named ring resources and the owned process were closed above.
  return receipt

def read_rows(receipt,archive_root):
 if receipt.get('schema')!='streamed-original-journal-v1'or not receipt.get('complete'):raise ValueError('incomplete_streamed_journal')
 root=Path(archive_root).resolve()
 if Path(receipt['archive']).resolve()!=root:raise ValueError('journal_archive_root_binding')
 manifest=json.loads((root/'manifest.json').read_text())
 if manifest['schema']!='original-journal-archive-v1'or manifest['error']is not None:raise ValueError('incomplete_journal_archive')
 ledger=manifest['streams'][str(receipt['stream'])]
 if not ledger['complete']or ledger['records']!=receipt['records']or ledger['raw_bytes']!=receipt['bytes']or ledger['sha256']!=receipt['sha256']:raise ValueError('journal_terminal_binding')
 compression=manifest.get('configuration',{}).get('compression','raw')
 if compression not in ('raw','xz'):raise ValueError('journal_compression')
 if compression=='xz':
  if (manifest.get('partial_segments')!=[] or list(root.glob('*.partial')) or
      any(v.get('complete')is not True or v.get('source_journal_dropped')!=0 or v.get('source_health_fault')!=0 for v in manifest['streams'].values())):
   raise ValueError('incomplete_journal_producer_drain')
  names=[r['name'] for r in manifest['segments']]
  if (names!=[f'{i:06d}.tv2j.xz' for i in range(len(names))] or
      sorted(p.name for p in root.glob('*.tv2j*'))!=names or
      sum(r['bytes'] for r in manifest['segments'])!=manifest['bytes'] or
      sum(r['records'] for r in manifest['segments'])!=sum(v['records'] for v in manifest['streams'].values())):
   raise ValueError('journal_compressed_inventory')
 count=rawbytes=0;digest=hashlib.sha256();all_counts=defaultdict(int);all_bytes=defaultdict(int);all_hashes=defaultdict(hashlib.sha256)
 for segment in manifest['segments']:
  if Path(segment['name']).name!=segment['name']or not segment['name'].endswith('.tv2j.xz'if compression=='xz'else'.tv2j'):raise ValueError('journal_segment_name')
  path=root/segment['name']
  if path.is_symlink()or path.resolve().parent!=root:raise ValueError('journal_segment_path')
  if path.stat().st_size!=segment['bytes']or hashlib.sha256(path.read_bytes()).hexdigest()!=segment['sha256']:raise ValueError('journal_segment_hash')
  segment_count=segment_bytes=0;record_hash=hashlib.sha256();payload_hash=hashlib.sha256()
  with _open_segment(path,compression)as f:
   while header:=f.read(BLOCK.size):
    if len(header)!=BLOCK.size:raise ValueError('journal_block_header')
    magic,stream,sequence,size,compressed_size,crc=BLOCK.unpack(header)
    if magic!=b'TV2J'or not 0<size<=32768 or not 0<compressed_size<=65536:raise ValueError('journal_block_bounds')
    compressed=f.read(compressed_size)
    if len(compressed)!=compressed_size:raise ValueError('journal_block_truncated')
    decoder=zlib.decompressobj();raw=decoder.decompress(compressed,size+1)
    if not decoder.eof or decoder.unused_data or decoder.unconsumed_tail:raise ValueError('journal_block_compression')
    if len(raw)!=size or zlib.crc32(raw)!=crc:raise ValueError('journal_block_crc')
    if compression=='xz':
     if str(stream) not in manifest['streams'] or sequence!=all_counts[stream]+1:raise ValueError('journal_original_sequence')
     all_counts[stream]+=1;all_bytes[stream]+=4+len(raw);all_hashes[stream].update(struct.pack('<QI',sequence,len(raw))+raw)
     segment_count+=1;segment_bytes+=len(header)+len(compressed);record_hash.update(header+compressed)
     payload_hash.update(struct.pack('<QII',sequence,stream,len(raw))+raw)
    if stream==receipt['stream']:
     if sequence!=count+1:raise ValueError('journal_original_sequence')
     count+=1;rawbytes+=4+len(raw);digest.update(struct.pack('<QI',sequence,len(raw))+raw);yield json.loads(raw)
  if compression=='xz' and (segment_count!=segment['records'] or segment_bytes!=segment['record_bytes'] or record_hash.hexdigest()!=segment['record_sha256'] or payload_hash.hexdigest()!=segment['payload_sha256']):raise ValueError('journal_compressed_segment_accounting')
 if compression=='xz':
  for stream,ledger in manifest['streams'].items():
   sid=int(stream)
   if all_counts[sid]!=ledger['records'] or all_bytes[sid]!=ledger['raw_bytes'] or all_hashes[sid].hexdigest()!=ledger['sha256']:raise ValueError('journal_compressed_ledger_accounting')
 if count!=receipt['records']or rawbytes!=receipt['bytes']or digest.hexdigest()!=receipt['sha256']:raise ValueError('journal_complete_prefix')


class ClosedJournalReader:
 """Independent incremental all-stream integrity; does not accept final receipts."""
 def __init__(self):self.counts=defaultdict(int);self.rawbytes=defaultdict(int);self.hashes=defaultdict(hashlib.sha256);self.records=0
 def consume(self,directory,row):
  from .rolling_evidence import checked_path
  path=checked_path(directory,row);count=rawbytes=0;record_hash=hashlib.sha256();payload_hash=hashlib.sha256()
  with _open_segment(path,'xz') as f:
   while header:=f.read(BLOCK.size):
    if len(header)!=BLOCK.size:raise ValueError('journal_block_header')
    magic,stream,sequence,size,n,crc=BLOCK.unpack(header)
    if magic!=b'TV2J' or str(stream) not in row['streams'] or not 0<size<=32768 or not 0<n<=65536:raise ValueError('journal_block_bounds')
    compressed=f.read(n);decoder=zlib.decompressobj();raw=decoder.decompress(compressed,size+1)
    if len(compressed)!=n or len(raw)!=size or not decoder.eof or decoder.unused_data or decoder.unconsumed_tail or zlib.crc32(raw)!=crc:raise ValueError('journal_block_integrity')
    if sequence!=self.counts[stream]+1:raise ValueError('journal_original_sequence')
    self.counts[stream]+=1;self.rawbytes[stream]+=4+len(raw);self.hashes[stream].update(struct.pack('<QI',sequence,len(raw))+raw)
    count+=1;rawbytes+=len(header)+n;record_hash.update(header+compressed);payload_hash.update(struct.pack('<QII',sequence,stream,len(raw))+raw)
  if (count!=row['records'] or rawbytes!=row['record_bytes'] or record_hash.hexdigest()!=row['record_sha256'] or payload_hash.hexdigest()!=row['payload_sha256']):raise ValueError('journal_segment_content_hash')
  self.records+=count
 def finish(self,manifest):
  if manifest.get('error') is not None:raise ValueError('incomplete_journal_archive')
  if self.records!=sum(v['records'] for v in manifest['streams'].values()) or not set(self.counts).issubset({int(k) for k in manifest['streams']}):raise ValueError('journal_complete_stream_inventory')
  for sid,row in manifest['streams'].items():
   k=int(sid)
   if row.get('complete') is not True or row.get('source_journal_dropped')!=0 or row.get('source_health_fault')!=0 or row['records']!=self.counts[k] or row['raw_bytes']!=self.rawbytes[k] or row['sha256']!=self.hashes[k].hexdigest():raise ValueError('incomplete_journal_producer_drain')
  return dict(complete=True,records=self.records,streams=len(manifest['streams']))
