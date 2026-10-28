"""Optional bounded exact worker evidence, isolated from the actuator owner.

Only immutable bytes enter the two independent producer-to-recorder queues. Recorder stalls or
retention exhaustion lose evidence visibly; they cannot wait on the owner.
The files contain trusted local pickle snapshots, never an external protocol.
"""
from __future__ import annotations

import hashlib
import json
import multiprocessing as mp
import os
from pathlib import Path
from queue import Empty, Full
import struct
import time

from .shared_slot import AtomicValue, SharedFlag, LatestSharedSlot

MAX_RAW_BYTES = 1_048_576
MAX_METADATA_BYTES = 16_384
HEADER = struct.Struct("!I")
DISK_POLICY = 'segmented_exact_plans_disk_ledger_v1'


class _ArchiveQueue:
    def __init__(self,capacity):
        slots=[]
        try:
            for _ in range(capacity):slots.append(LatestSharedSlot(capacity=MAX_RAW_BYTES+MAX_METADATA_BYTES+256))
            self.slots=tuple(slots);self.written,self.read=AtomicValue(0),AtomicValue(0)
        except BaseException:
            for slot in slots:slot.close()
            raise

    def put_nowait(self, value):
        written=self.written.value
        if written >= (1 << 63)-1 or written-self.read.value >= len(self.slots):
            raise Full
        self.slots[written % len(self.slots)].put_nowait(value)
        self.written.value=written+1

    def get_nowait(self):
        read=self.read.value
        if read>=self.written.value:
            raise Empty
        value=self.slots[read % len(self.slots)].get_nowait()
        self.read.value=read+1
        return value

    def get(self, timeout):
        deadline=time.monotonic()+timeout
        while True:
            try:return self.get_nowait()
            except Empty:
                if time.monotonic()>=deadline:raise
                time.sleep(.001)

    def cancel_join_thread(self):
        pass  # Fixed shared slots have no feeder.

    def close(self):
        for slot in self.slots:slot.close()


class _PackedArchiveQueue:
    """Same finite SPSC records in one allocation instead of64 mappings."""
    def __init__(self, capacity):
        from .shared_frame_fifo import SharedFrameFifo, MAX_MESSAGE_LIMIT
        self.frames = SharedFrameFifo(capacity, message_limit=MAX_MESSAGE_LIMIT)

    def put_nowait(self, value):self.frames.put_nowait(value)
    def get_nowait(self):return self.frames.get_nowait()
    def cancel_join_thread(self):pass
    def close(self):self.frames.close()


def _write_once(path, data):
    with path.open("xb") as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())


class ArchiveReconciliation:
    """Finite cross-stream identity/hash accounting, independent of arrival order."""
    def __init__(self, maximum):
        self.maximum=maximum;self.rows={};self.errors=set();self.last_accepted=None

    def add(self,metadata):
        identity=metadata.get('identity');kind=metadata['kind'];serial=metadata['serial']
        if type(identity) is not str or not 0<len(identity)<=256:
            self.errors.add('invalid_identity');return
        if identity not in self.rows:
            if len(self.rows)>=self.maximum:self.errors.add('identity_capacity');return
            self.rows[identity]={}
        row=self.rows[identity]
        if kind in row:self.errors.add('duplicate_'+kind);return
        row[kind]=metadata
        if kind=='accepted_job':
            previous=self.last_accepted
            expected_version=2 if previous is None else previous['slot_version']+2
            expected_serial=1 if previous is None else previous['serial']+1
            replaced=metadata.get('replaced_before_ack');total=metadata.get('overwrite_total')
            valid=(type(replaced) is bool and type(total) is int and total>=0 and
                type(metadata.get('slot_version')) is int and type(metadata.get('previous_version')) is int and
                metadata.get('slot_version')==expected_version and serial==expected_serial and
                metadata.get('previous_identity')==(None if previous is None else previous['identity']) and
                metadata.get('previous_version')==(0 if previous is None else previous['slot_version']) and
                total==(0 if previous is None else previous['overwrite_total'])+int(replaced) and
                (previous is not None or not replaced))
            if not valid:self.errors.add('invalid_accepted_publication_chain')
            else:
                if replaced:self.rows[previous['identity']]['superseded_by']=identity
                self.last_accepted=metadata
        if 'accepted_job' in row and 'job' in row:
            if row['accepted_job']['raw_sha256']!=row['job']['raw_sha256']:
                self.errors.add('accepted_received_bytes_mismatch')
        if 'job' in row and 'result' in row and row['job']['serial']!=row['result']['serial']:
            self.errors.add('worker_serial_mismatch')

    def summary(self):
        return {'identities':len(self.rows),'errors':sorted(self.errors),
            'accepted_without_receive':sum('accepted_job' in row and 'job' not in row and 'superseded_by' not in row for row in self.rows.values()),
            'superseded_before_receive':sum('accepted_job' in row and 'job' not in row and 'superseded_by' in row for row in self.rows.values()),
            'received_despite_replacement':sum('job' in row and 'superseded_by' in row for row in self.rows.values()),
            'overwrite_total':0 if self.last_accepted is None else self.last_accepted.get('overwrite_total'),
            'received_without_accepted':sum('job' in row and 'accepted_job' not in row for row in self.rows.values()),
            'results_without_receive':sum('result' in row and 'job' not in row for row in self.rows.values()),
            'pending_jobs':sum('job' in row and 'result' not in row for row in self.rows.values())}


def _record(directory,queues,closing,counts,health,pending_jobs,failure,max_jobs,max_bytes):
    directory=Path(directory);streams=[];dirty=set();last_received=time.monotonic()
    durability={'sync_calls':0,'max_flush_and_sync_ns':0}
    try:
        directory.mkdir(parents=True,exist_ok=False)
        for name in ('records.bin','accepted.bin'):
            streams.append((directory/name).open('xb'))
        unmatched=set()
        ledger=ArchiveReconciliation(max_jobs);seen=[0,0];kept=[0,0];sizes=[0,0];unsynced=0;turn=0
        def durable():
            nonlocal unsynced
            if unsynced:
                for index in sorted(dirty):
                    stream=streams[index];started=time.monotonic_ns()
                    stream.flush();os.fsync(stream.fileno())
                    durability['sync_calls']+=1
                    durability['max_flush_and_sync_ns']=max(durability['max_flush_and_sync_ns'],time.monotonic_ns()-started)
                dirty.clear()
                unsynced=0
            for i in range(2):
                counts[i]['processed'].value=seen[i];counts[i]['retained'].value=kept[i]
                counts[i]['bytes'].value=sizes[i]
            pending_jobs.value=len(unmatched)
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
                if serial>max_jobs or sum(sizes)+len(framed)>max_bytes:
                    counts[i]['retention_drops'].value+=1;health.value=2
                else:
                    streams[i].write(framed);sizes[i]+=len(framed);kept[i]+=1;unsynced+=1;dirty.add(i)
                    ledger.add(metadata)
                    if i==0:
                        if kind=='job':unmatched.add(serial)
                        elif serial in unmatched:unmatched.remove(serial)
                        else:health.value=2
                    if ledger.errors:health.value=2
                seen[i]+=1
            turn=1-turn
            if not received:
                if time.monotonic()-last_received>=.02:durable()
                time.sleep(.001)
            else:
                last_received=time.monotonic()
                if unsynced>=8:durable()
        reconciliation=ledger.summary()
        # An interrupted job is incomplete, not a failed durable writer.
        # Completion accounts exact latest-slot replacements and requires each received result.
        if any(reconciliation[name] for name in ('errors','received_without_accepted','results_without_receive')):health.value=2
        summary={'schema':3,'format':'framed-json-and-exact-pickle-v1','reconciliation':reconciliation,'writer_health':health.value,
            'streams':[{key:value.value for key,value in stream.items()} for stream in counts],
            'max_jobs':max_jobs,'max_bytes':max_bytes,'durability':durability,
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

def read_archive(directory, *, stream="worker"):
    """Read bounded, hash-verified records; never implicitly unpickle evidence."""
    if stream not in ("worker", "accepted"):
        raise ValueError("unknown_archive_stream")
    summary=Path(directory)/'recorder.json'
    if summary.exists():
        with summary.open('rb')as file:raw=file.read(16385)
        if len(raw)>16384:raise ValueError('bounded_recorder_summary_required')
        if json.loads(raw).get('schema')==4:
            from .plan_segments import read_archive as read_segmented
            yield from read_segmented(directory,stream)
            return
    with (Path(directory)/("records.bin" if stream == "worker" else "accepted.bin")).open("rb") as stream:
        while True:
            prefix=stream.read(HEADER.size)
            if not prefix:
                return
            if len(prefix)!=HEADER.size:
                raise ValueError("truncated_archive_frame")
            size=HEADER.unpack(prefix)[0]
            if not HEADER.size<size<=MAX_RAW_BYTES+MAX_METADATA_BYTES+HEADER.size:
                raise ValueError("archive_frame_limit")
            frame=stream.read(size)
            if len(frame)!=size:
                raise ValueError("truncated_archive_frame")
            length=HEADER.unpack_from(frame)[0]
            if not 0<length<=MAX_METADATA_BYTES or length+HEADER.size>len(frame):
                raise ValueError("archive_metadata_limit")
            metadata=json.loads(frame[HEADER.size:HEADER.size+length])
            raw=frame[HEADER.size+length:]
            if metadata["raw_bytes"]!=len(raw) or metadata["raw_sha256"]!=hashlib.sha256(raw).hexdigest():
                raise ValueError("archive_hash_mismatch")
            yield metadata,raw


class WorkerArchive:
    """Two independent bounded SPSC journals; the parent owns cleanup.

    The worker alone writes records.bin; the owner alone writes accepted.bin.
    Both share the declared byte/identity retention limits and one recorder.
    """
    def __init__(self, directory, *, capacity=64, max_jobs=4096, max_bytes=134_217_728,
                 storage_policy=None, min_free_bytes=8*1024**3):
        # Evidence only: 50Hz x two job/result records x 500ms = 50 records,
        # plus finite burst headroom. Durable counters still wait for fsync;
        # a longer/full/unavailable sink remains a visible evidence failure.
        from .lifetime import ensure_owned_scope, register_owned_child
        ensure_owned_scope()
        if any(type(v) is not int or v < 1 for v in (capacity,max_jobs,max_bytes)):
            raise ValueError("positive_archive_bounds_required")
        if storage_policy not in (None, DISK_POLICY):raise ValueError('explicit_planner_archive_policy_required')
        if storage_policy is not None and (capacity>64 or max_jobs>(1<<63)-1
                or not 4*1024**2<=max_bytes<=512*1024**2
                or type(min_free_bytes)is not int or min_free_bytes<0):
            raise ValueError('bounded_disk_planner_archive_required')
        self.directory=str(directory)
        self.max_jobs,self.max_bytes=max_jobs,max_bytes;self.storage_policy=storage_policy
        self.storage_reservation_bytes=0 if storage_policy is None else 2*max(16,min(16384,max_bytes//(4*4096)))*4096+131072+16384
        self.queues=[];self.process=None;self._cleanup=None
        try:
            queue_factory=_ArchiveQueue if storage_policy is None else _PackedArchiveQueue
            for _ in range(2):self.queues.append(queue_factory(capacity))
            self.queue=self.queues[0]
            self.closing=SharedFlag();self.health=AtomicValue(0);self.pending_jobs=AtomicValue(0)
            self.counts=tuple({key:AtomicValue(0) for key in
                ('offered','offer_drops','processed','retained','retention_drops','bytes')} for _ in range(2))
            # Existing worker-stream fields retain their original meaning.
            for name in ('offered','offer_drops','processed','retained','retention_drops'):
                setattr(self,name,self.counts[0][name])
            self.bytes_written=self.counts[0]['bytes']
            context=mp.get_context('spawn');self.failure=context.RawArray('c',512)
            target=_record;args=(self.directory,self.queues,self.closing,
                self.counts,self.health,self.pending_jobs,self.failure,max_jobs,max_bytes)
            if storage_policy is not None:
                from .worker_archive_disk import record
                target=record;args=(*args,min_free_bytes)
            self.process=context.Process(target=target,args=args,name='teleop-v2-worker-evidence')
            self.process.start();register_owned_child(self.process,'worker-archive')
        except BaseException:
            if self.process is not None and self.process.pid is not None:
                self.closing.set();self.process.join(.1)
                if self.process.is_alive():self.process.kill();self.process.join(1)
            for queue in self.queues:queue.close()
            raise

    def publisher(self):
        return self._publisher(0)

    def accepted_publisher(self):
        return self._publisher(1)

    def _publisher(self,index):
        c=self.counts[index]
        return ArchivePublisher(self.queues[index],c['offered'],c['offer_drops'],self.health,c['processed'])

    def close(self, timeout_s=.5, *, input_overwrites=None):
        if self._cleanup is not None:return self._cleanup
        self.closing.set();self.process.join(timeout_s);forced=self.process.is_alive()
        if forced:
            self.process.terminate();self.process.join(.05)
            if self.process.is_alive():self.process.kill();self.process.join(.2)
        for queue in self.queues:queue.close()
        counts=[{key:value.value for key,value in row.items()} for row in self.counts]
        reconciliation=None;summary_failure=None
        if not forced and self.process.exitcode==0 and self.health.value>0:
            try:
                with (Path(self.directory)/'recorder.json').open('rb') as stream:raw=stream.read(16385)
                if len(raw)>16384:raise ValueError('bounded_recorder_summary_required')
                reconciliation=json.loads(raw)['reconciliation']
            except (OSError,ValueError,KeyError,TypeError) as error:
                summary_failure=type(error).__name__+':'+str(error)
        overwrite_matches=(reconciliation is not None and
            (input_overwrites is None or reconciliation['overwrite_total']==input_overwrites))
        complete=(not forced and self.process.exitcode==0 and self.health.value==1 and all(
            row['offered']==row['processed']==row['retained'] and row['offer_drops']==row['retention_drops']==0 for row in counts)
            and reconciliation is not None and overwrite_matches and not any(reconciliation[key] for key in
                ('errors','accepted_without_receive','received_without_accepted','results_without_receive','pending_jobs')))
        self._cleanup={"enabled":True,"complete":complete,"directory":self.directory,
            "exit_code":self.process.exitcode,"forced":forced,"writer_health":self.health.value,
            **{key:counts[0][key] for key in ('offered','processed','retained','offer_drops','retention_drops')},
            "bytes_written":counts[0]['bytes'],"max_jobs":self.max_jobs,"max_bytes":self.max_bytes,
            "pending_jobs":self.pending_jobs.value,"accepted_jobs":counts[1],
            "total_bytes_written":sum(row['bytes'] for row in counts),"reconciliation":reconciliation,
            "input_overwrites":input_overwrites,"overwrite_accounting_matches":overwrite_matches,
            "failure":self.failure.value.decode(errors="replace"),"summary_failure":summary_failure}
        self._cleanup['storage_policy']=self.storage_policy
        self._cleanup['storage_reservation_bytes']=self.storage_reservation_bytes
        return self._cleanup

    @property
    def storage_bytes(self):
        # Charge unacknowledged frames at their maximum possible disk size.
        # Read processed before bytes: the writer publishes bytes first.
        total=self.storage_reservation_bytes
        for row in self.counts:
            offered,processed=row['offered'].value,row['processed'].value
            total+=row['bytes'].value+max(0,offered-processed)*(MAX_RAW_BYTES+MAX_METADATA_BYTES+2*HEADER.size)
        return total


class ArchivePublisher:
    """One producer per bounded FIFO; immutable records without a feeder."""
    def __init__(self, queue, offered, drops, health, processed):
        self.queue,self.offered,self.drops,self.health=queue,offered,drops,health
        self.processed=processed

    def offer(self, serial, kind, raw, metadata):
        try:
            if self.health.value < 0 or type(raw) is not bytes or len(raw)>MAX_RAW_BYTES:
                raise ValueError("archive_unavailable_or_record_limit")
            encoded=json.dumps(dict(metadata,serial=serial,kind=kind),sort_keys=True,
                               separators=(",",":"),allow_nan=False).encode()
            if len(encoded)>MAX_METADATA_BYTES:
                raise ValueError("archive_metadata_limit")
            message=HEADER.pack(len(encoded))+encoded+raw
            self.queue.put_nowait(message)
        except (Full,TypeError,ValueError,OverflowError,RecursionError):
            self.drops.value += 1
            return False
        self.offered.value += 1
        return True

    def close_producer(self):
        # Shutdown only: a bounded acknowledgement window drains accepted
        # records normally. A blocked recorder cannot prevent child exit.
        deadline=time.monotonic()+.05
        while self.health.value>=0 and self.processed.value<self.offered.value and time.monotonic()<deadline:
            time.sleep(.001)
        self.queue.cancel_join_thread()
