"""Isolated disk ledger and segmented originals; no actuator authority."""
import hashlib,json,os,time
from pathlib import Path
from queue import Empty
from .worker_archive import HEADER,MAX_RAW_BYTES,MAX_METADATA_BYTES,_write_once
from .plan_ledger import DiskReconciliation
from .plan_segments import Segments as BaseSegments
class Segments(BaseSegments):
 def flush(self):
  if self.file is not None:self.file.flush()
 def fileno(self):return self.file.fileno()

def record(directory,queues,closing,counts,health,pending_jobs,failure,max_jobs,max_bytes,min_free_bytes):
    directory=Path(directory);streams=[];dirty=set();last_received=time.monotonic();ledger=None
    ledger_pages=max(16,min(16384,max_bytes//(4*4096)));ledger_budget=ledger_pages*4096;raw_budget=max_bytes-2*ledger_budget-147456
    if raw_budget<=MAX_RAW_BYTES:raise ValueError('bounded_raw_and_ledger_reserve_required')
    durability={'sync_calls':0,'max_flush_and_sync_ns':0}
    try:
        directory.mkdir(parents=True,exist_ok=False)
        def free_space():
            stat=os.statvfs(directory)
            if stat.f_bavail*stat.f_frsize<min_free_bytes:raise OSError('planner_archive_free_space_reserve')
        free_space()
        for name in ('records','accepted'):
            streams.append(Segments(directory,name,2*1024**2))
        ledger=DiskReconciliation(directory/'identities.sqlite',max_pages=ledger_pages);seen=[0,0];kept=[0,0];sizes=[0,0];unsynced=0;turn=0
        def durable():
            nonlocal unsynced
            if unsynced:
                free_space()
                for index in sorted(dirty):
                    stream=streams[index];started=time.monotonic_ns()
                    stream.flush();os.fsync(stream.fileno())
                    durability['sync_calls']+=1
                    durability['max_flush_and_sync_ns']=max(durability['max_flush_and_sync_ns'],time.monotonic_ns()-started)
                ledger.rows.durable()
                dirty.clear()
                unsynced=0
            for i in range(2):
                counts[i]['bytes'].value=sizes[i]
                counts[i]['retained'].value=kept[i];counts[i]['processed'].value=seen[i]
            pending_jobs.value=ledger.summary()['pending_jobs']
        health.value=1
        while True:
            if closing.is_set() and all(seen[i]>=counts[i]['offered'].value for i in range(2)):
                durable();break
            received=False
            # Alternate first choice; one bounded dequeue from each producer.
            for i in (turn,1-turn):
                try:message=queues[i].get_nowait()
                except Empty:continue
                received=True
                length=HEADER.unpack_from(message)[0]
                if not 0<length<=MAX_METADATA_BYTES:raise ValueError('archive_metadata_limit')
                metadata=json.loads(message[HEADER.size:HEADER.size+length]);raw=message[HEADER.size+length:]
                serial,kind=metadata['serial'],metadata['kind']
                if (type(serial) is not int or serial<1 or len(raw)>MAX_RAW_BYTES or
                    kind not in (('job','result') if i==0 else ('accepted_job',))):raise ValueError('archive_record_limit')
                metadata.update(raw_sha256=hashlib.sha256(raw).hexdigest(),raw_bytes=len(raw))
                encoded=json.dumps(metadata,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
                if len(encoded)>MAX_METADATA_BYTES:raise ValueError('archive_metadata_limit')
                body=HEADER.pack(len(encoded))+encoded+raw;framed=HEADER.pack(len(body))+body
                if serial>max_jobs or sum(sizes)+len(framed)>raw_budget:
                    counts[i]['retention_drops'].value+=1;health.value=2
                else:
                    streams[i].write(framed);sizes[i]+=len(framed);kept[i]+=1;unsynced+=1;dirty.add(i)
                    ledger.add(metadata)
                    if ledger.errors:health.value=2
                seen[i]+=1
            turn=1-turn
            if not received:
                if time.monotonic()-last_received>=.02:durable()
                time.sleep(.001)
            else:
                last_received=time.monotonic()
                if unsynced>=8:durable()
        for stream in streams:stream.close()
        manifest=json.dumps({name:stream.segments for name,stream in zip(('worker','accepted'),streams)},sort_keys=True,separators=(',',':')).encode()+b'\n'
        if len(manifest)>131072:raise ValueError('bounded_plan_segment_manifest')
        _write_once(directory/'segments.json',manifest)
        reconciliation=ledger.summary()
        # An interrupted job is incomplete, not a failed durable writer.
        # Completion accounts exact latest-slot replacements and requires each received result.
        if any(reconciliation[name] for name in ('errors','received_without_accepted','results_without_receive')):health.value=2
        summary={'schema':4,'format':'segmented-framed-json-and-exact-pickle-v1','segment_manifest':{'name':'segments.json','bytes':len(manifest),'sha256':hashlib.sha256(manifest).hexdigest()},'ledger_bytes':(directory/'identities.sqlite').stat().st_size,'reserved_ledger_and_rollback_bytes':2*ledger_budget,'raw_quota_bytes':raw_budget,'reconciliation':reconciliation,'writer_health':health.value,
            'streams':[{key:value.value for key,value in stream.items()} for stream in counts],
            'max_jobs':max_jobs,'max_bytes':max_bytes,'min_free_bytes':min_free_bytes,'durability':durability,
            **{key:counts[0][key].value for key in ('offered','processed','retained','retention_drops')},
            'bytes_written':counts[0]['bytes'].value,'pending_jobs':pending_jobs.value}
        _write_once(directory/'recorder.json',json.dumps(summary,sort_keys=True).encode()+b'\n')
        fd=os.open(directory,os.O_RDONLY|os.O_DIRECTORY)
        try:os.fsync(fd)
        finally:os.close(fd)
    except BaseException as error:
        failure.value=(type(error).__name__+':'+str(error))[:500].encode()[:500];health.value=-1
    finally:
        for stream in streams:stream.close()
        if ledger is not None:ledger.rows.close()
