"""Bounded single-producer recorder. Compression, quota and disk work are isolated.

Pickle is internal evidence only. Nothing from a network may enter the reader
as executable pickle. A complete slot is published atomically after its copy;
consumer/producer death cannot leave a mutex or partial record to be accepted.
"""
from pathlib import Path
from contextlib import contextmanager
import sys
import ctypes,hashlib,json,lzma,multiprocessing as mp,os,pickle,struct,threading,time,zlib
from multiprocessing.shared_memory import SharedMemory
from .shared_slot import _atomics
from .lifetime import shared_memory_name,register_owned_child
BODY_INTERVAL_FLAG=1<<31
HEADER=64
SLOT=struct.Struct('<IIQI')  # length, stream, original producer sequence, crc
RECORD=struct.Struct('<4sQIIII')  # magic, sequence, stream, raw/compressed lengths, crc

class RecordRing:
    def __init__(self,capacity=4096,max_payload=32768):
        if type(capacity)is not int or not 2<=capacity<=4096 or type(max_payload)is not int or not 1024<=max_payload<=65536:
            raise ValueError('bounded_record_ring_required')
        self.capacity,self.max_payload=capacity,max_payload;self.stride=SLOT.size+max_payload
        self.memory=SharedMemory(name=shared_memory_name(),create=True,size=HEADER+capacity*self.stride)
        self.owner=os.getpid();self.thread=threading.get_ident();self.closed=False;self._init();self.memory.buf[:HEADER]=b'\0'*HEADER
        self.offered=self.dropped=self.reentrant=0;self.sequence=0;self._offering=False
    def _init(self):
        self.address=ctypes.addressof(ctypes.c_char.from_buffer(self.memory.buf));_,self.load_fn,self.store_fn,check=_atomics()
        if self.address%8 or not check(8,self.address):raise RuntimeError('native_lock_free_record_counters_required')
    def load(self,offset):return self.load_fn(self.address+offset,5)
    def store(self,offset,value):self.store_fn(self.address+offset,value,5)
    def __getstate__(self):return dict(name=self.memory.name,capacity=self.capacity,max_payload=self.max_payload,stride=self.stride,owner=self.owner,thread=self.thread)
    def __setstate__(self,state):
        self.__dict__.update(state);self.memory=SharedMemory(name=state['name']);self.closed=False;self._init()
    def offer(self,stream,data):
        if os.getpid()!=self.owner or threading.get_ident()!=self.thread or self.closed:raise RuntimeError('one_original_recorder_producer_required')
        # One thread can still reenter through a GC/signal callback. Never let
        # that nested offer reuse the outer publication slot or sequence.
        if self._offering:
            self.offered+=1;self.sequence+=1;self.dropped+=1;self.reentrant+=1;return False
        self._offering=True
        try:
            self.offered+=1;self.sequence+=1;sequence=self.sequence
            if type(stream)is not int or not 0<=stream<2**32 or type(data)is not bytes or not 0<len(data)<=self.max_payload:
                self.dropped+=1;return False
            head,tail=self.load(0),self.load(8)
            if self.load(16)!=1 or self.load(40) or head-tail>=self.capacity or head>=2**64-1:
                self.dropped+=1;return False
            start=HEADER+(head%self.capacity)*self.stride
            # CRC is checked by the writer and by offline replay. No disk/lock here.
            self.memory.buf[start:start+SLOT.size]=SLOT.pack(len(data),stream,sequence,zlib.crc32(data))
            self.memory.buf[start+SLOT.size:start+SLOT.size+len(data)]=data
            self.store(0,head+1);return True
        except BaseException:
            self.dropped+=1;raise
        finally:self._offering=False
    def take(self):
        if os.getpid()==self.owner:raise RuntimeError('separate_recorder_consumer_required')
        tail,head=self.load(8),self.load(0)
        if tail==head:return None
        start=HEADER+(tail%self.capacity)*self.stride
        size,stream,sequence,crc=SLOT.unpack(bytes(self.memory.buf[start:start+SLOT.size]))
        if not 0<size<=self.max_payload:raise ValueError('record_slot_length')
        data=bytes(self.memory.buf[start+SLOT.size:start+SLOT.size+size])
        if zlib.crc32(data)!=crc:raise ValueError('record_slot_crc')
        self.store(8,tail+1);return sequence,stream,data,crc
    def close(self):
        if self.closed:return
        self.closed=True;self.memory.close()
        if os.getpid()==self.owner:self.memory.unlink()

def _fsync_directory(path):
    fd=os.open(str(path),os.O_RDONLY|getattr(os,'O_DIRECTORY',0))
    try:os.fsync(fd)
    finally:os.close(fd)

def _publish_json_atomic(path,value):
    temporary=path.with_name(path.name+'.partial')
    with temporary.open('x',encoding='utf-8') as target:
        target.write(json.dumps(value,indent=2)+'\n');target.flush();os.fsync(target.fileno())
    os.replace(temporary,path);_fsync_directory(path.parent)

@contextmanager
def _segment_phase(observer,name):
    """Optional passive hook cannot suppress I/O failure or replace its result."""
    context=None;entered=False;error=(None,None,None)
    try:
        context=observer(name);context.__enter__();entered=True
    except Exception:pass
    try:yield
    except BaseException:
        error=sys.exc_info();raise
    finally:
        if entered:
            try:context.__exit__(*error)
            except Exception:pass

class _SegmentSink:
    """One bounded original segment; completed XZ members precede durable ACKs."""
    def __init__(self,directory,index,compression,*,suffix='.tv2r',phase_observer=None):
        if compression not in ('raw','xz') or suffix not in ('.tv2r','.tv2j'):raise ValueError('original_segment_format')
        self.compression=compression
        self.name=f'{index:06d}'+suffix+('.xz'if compression=='xz'else'')
        self.final_path=Path(directory)/self.name
        self.temporary_path=Path(directory)/(self.name+'.partial') if compression=='xz' else self.final_path
        self.stream=self.temporary_path.open('xb')
        self.encoder=lzma.LZMACompressor(format=lzma.FORMAT_XZ,preset=1)if compression=='xz'else None
        self.file_hash=hashlib.sha256();self.record_hash=hashlib.sha256();self.payload_hash=hashlib.sha256()
        self.records=0;self.first_sequence=None;self.last_sequence=None;self.raw_bytes=0;self.stored_bytes=0;self.closed=False;self.committed=False;self.dirty=False;self.members=0
        self.phase_observer=phase_observer
    def _write(self,data,quota_bytes,total_bytes):
        if not data:return 0
        if total_bytes+len(data)>quota_bytes:raise RuntimeError('diagnostic_storage_exhausted')
        count=self.stream.write(data)
        if count!=len(data):raise OSError('short_record_segment_write')
        self.file_hash.update(data);self.stored_bytes+=count;return count
    def write_block(self,block,quota_bytes,total_bytes):
        if self.compression=='xz' and self.encoder is None:
            self.encoder=lzma.LZMACompressor(format=lzma.FORMAT_XZ,preset=1)
        data=self.encoder.compress(block)if self.encoder is not None else block
        count=self._write(data,quota_bytes,total_bytes);self.dirty=True;return count
    def durable(self,quota_bytes,total_bytes):
        if not self.dirty:return 0
        # LZMA has no sync flush: finish this complete member before fsync.
        # The next write starts another member in the same bounded segment.
        encoder=self.encoder;self.encoder=None
        if self.phase_observer is None:
            extra=self._write(encoder.flush(),quota_bytes,total_bytes)if encoder is not None else 0
            self.stream.flush();os.fsync(self.stream.fileno());self.dirty=False
        else:
            with _segment_phase(self.phase_observer,'encoder_flush_write'):
                extra=self._write(encoder.flush(),quota_bytes,total_bytes)if encoder is not None else 0
            with _segment_phase(self.phase_observer,'stream_flush_fsync'):
                self.stream.flush();os.fsync(self.stream.fileno());self.dirty=False
        self.members+=int(encoder is not None)
        return extra
    def add_record(self,sequence,stream,data,block):
        self.record_hash.update(block)
        self.payload_hash.update(struct.pack('<QII',sequence,stream,len(data)));self.payload_hash.update(data)
        self.records+=1;self.first_sequence=sequence if self.first_sequence is None else self.first_sequence
        self.last_sequence=sequence;self.raw_bytes+=len(block)
    def finish(self,quota_bytes,total_bytes):
        extra=self.durable(quota_bytes,total_bytes)
        self.stream.close();self.closed=True
        if self.compression=='xz':
            os.replace(self.temporary_path,self.final_path);_fsync_directory(self.final_path.parent)
        self.committed=True;return extra
    def abort(self):
        if not self.closed:
            try:self.stream.flush();os.fsync(self.stream.fileno())
            finally:self.stream.close();self.closed=True
    def manifest(self):
        if not self.committed:raise RuntimeError('uncommitted_record_segment')
        return dict(name=self.name,records=self.records,first_sequence=self.first_sequence,
            last_sequence=self.last_sequence,raw_bytes=self.raw_bytes,stored_bytes=self.stored_bytes,
            record_sha256=self.record_hash.hexdigest(),payload_sha256=self.payload_hash.hexdigest(),
            file_sha256=self.file_hash.hexdigest())

def _open_segment(path,compression):
    if compression not in ('raw','xz'):raise ValueError('original_segment_compression')
    return lzma.open(path,'rb')if compression=='xz'else Path(path).open('rb')

def _write(ring,directory,quota_bytes,min_free_bytes,segment_bytes,write_delay_s,compression,rolling_root=None):
    import resource
    import shutil
    import numpy as np
    from .rolling_evidence import Feed
    feed=Feed(directory,rolling_root,'owner') if rolling_root else None
    segment_started=time.monotonic_ns()
    path=Path(directory);output=None;total=records=segment=0;segment_size=0;error=None;last=0
    delta_streams=set();body_interval_streams=set();previous={};segment_manifest=[];peak_staging=0
    started=time.monotonic_ns();cpu_started=time.thread_time_ns();normalization_cpu=normalization_count=0
    try:
        ring.store(16,1)
        while True:
            ring.store(56,time.monotonic_ns())
            if feed:feed.guard()
            item=ring.take()
            if item is None:
                if ring.load(40):break
                time.sleep(.001);continue
            sequence,stream,data,crc=item
            if sequence<=last:raise ValueError('record_sequence_regressed')
            last=sequence
            if stream==0:
                registration=pickle.loads(data)  # Owned producer only, never network.
                normalization=registration['metadata'].get('producer_normalization')
                if normalization is not None:
                    if normalization!='owned-body-interval-v1' or registration['metadata'].get('encoding')!='owned-pickle5' or registration['name']!='runtime-events':
                        raise ValueError('exact_owned_body_normalization_stream')
                    from .body_evidence import decode_owned_interval,_clean_body_interval
                    from .motion import JointState
                    from .domain import SourceTime,PresentedFrame,FrameReference
                    body_interval_streams.add(registration['stream'])
                if registration['metadata'].get('encoding')in('physics-fixed-layout-v1','complete-body-physics-fixed-layout-v1'):
                    delta_streams.add(registration['stream'])
            if stream&BODY_INTERVAL_FLAG:
                stream&=~BODY_INTERVAL_FLAG
                if stream not in body_interval_streams:raise ValueError('unregistered_owned_body_interval')
                normalization_started=time.thread_time_ns()
                event=decode_owned_interval(data,ring.max_payload)  # Owned ring producer only.
                if type(event)is not dict or event.get('kind')!='guarded_motion_interval':
                    raise ValueError('exact_owned_body_interval_graph')
                data=pickle.dumps(_clean_body_interval(event),protocol=5)
                if not 0<len(data)<=ring.max_payload:raise ValueError('bounded_normalized_body_interval')
                crc=zlib.crc32(data)
                normalization_cpu+=time.thread_time_ns()-normalization_started;normalization_count+=1
            prior=previous.get(stream);delta=stream in delta_streams and prior is not None and len(prior)==len(data) and len(data)%8==0
            encoded=np.bitwise_xor(np.frombuffer(data,dtype='<u8'),np.frombuffer(prior,dtype='<u8')).tobytes()if delta else data
            compressed=zlib.compress(encoded,0 if compression=='xz' else 1);magic=b'TV2D'if delta else b'TV2R'
            block=RECORD.pack(magic,sequence,stream,len(data),len(compressed),crc)+compressed
            if records%(128 if compression=='xz'else 512)==0 and shutil.disk_usage(path).free<min_free_bytes:
                ring.store(16,2);raise RuntimeError('diagnostic_storage_exhausted')
            if output is None or segment_size+len(block)>segment_bytes or (feed and time.monotonic_ns()-segment_started>=2_000_000_000):
                if output is not None:
                    total+=output.finish(feed.quota(quota_bytes) if feed else quota_bytes,total);peak_staging=max(peak_staging,output.stored_bytes if compression=='xz'else 0)
                    segment_manifest.append(output.manifest())
                    if feed:feed.commit(segment_manifest[-1])
                    output=None;ring.store(32,total)
                output=_SegmentSink(path,segment,compression);segment+=1;segment_size=0;previous.clear();segment_started=time.monotonic_ns()
                if delta:
                    compressed=zlib.compress(data,0 if compression=='xz' else 1);block=RECORD.pack(b'TV2R',sequence,stream,len(data),len(compressed),crc)+compressed
            if write_delay_s:time.sleep(write_delay_s)
            total+=output.write_block(block,feed.quota(quota_bytes) if feed else quota_bytes,total)
            output.add_record(sequence,stream,data,block)
            segment_size+=len(block);peak_staging=max(peak_staging,output.stored_bytes if compression=='xz'else 0);records+=1
            if stream in delta_streams:previous[stream]=data
            ring.store(24,records);ring.store(32,total)
    except BaseException as exc:
        error=repr(exc)
        if isinstance(exc,RuntimeError)and str(exc)=='diagnostic_storage_exhausted':ring.store(16,2)
        elif ring.load(16)!=2:ring.store(16,3)
    finally:
        if output is not None:
            if error is None:
                try:
                    total+=output.finish(feed.quota(quota_bytes) if feed else quota_bytes,total);peak_staging=max(peak_staging,output.stored_bytes if compression=='xz'else 0)
                    segment_manifest.append(output.manifest())
                    if feed:feed.commit(segment_manifest[-1])
                except BaseException as exc:
                    error=repr(exc)
                    if isinstance(exc,RuntimeError)and str(exc)=='diagnostic_storage_exhausted':ring.store(16,2)
                    elif ring.load(16)!=2:ring.store(16,3)
            if error is not None:
                try:output.abort()
                except BaseException:pass
        ring.store(32,total)
        result=dict(records=records,bytes=total,segments=segment,segment_manifest=segment_manifest,
            compression=compression,error=error,last_sequence=last,thread_cpu_ns=time.thread_time_ns()-cpu_started,
            wall_elapsed_ns=time.monotonic_ns()-started,normalized_intervals=normalization_count,
            normalization_thread_cpu_ns=normalization_cpu,peak_segment_staging_bytes=peak_staging,
            writer_process_max_rss_bytes=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss*1024)
        try:_publish_json_atomic(path/'writer-result.json',result)
        except BaseException as exc:
            error=repr(exc);ring.store(16,3)
        if feed:feed.close(error)
        if error is None:ring.store(16,4)
        ring.close()

class StreamingRecorder:
    def __init__(self,directory,*,capacity=4096,max_payload=32768,quota_bytes=6*1024**3,min_free_bytes=8*1024**3,segment_bytes=64*1024**2,write_delay_s=0,compression='raw',rolling_root=None):
        if any(type(x)is not int or x<=0 for x in (quota_bytes,min_free_bytes,segment_bytes)):raise ValueError('finite_record_storage_bounds_required')
        if compression not in ('raw','xz'):raise ValueError('record_compression_must_be_raw_or_xz')
        self.directory=Path(directory);self.directory.mkdir(exist_ok=False);self.ring=RecordRing(capacity,max_payload);self.streams=[];self.closed=False
        self.process=mp.get_context('spawn').Process(target=_write,args=(self.ring,str(self.directory),quota_bytes,min_free_bytes,segment_bytes,write_delay_s,compression,rolling_root),name='teleop-original-recorder',daemon=True)
        self.process.start();register_owned_child(self.process,'original-stream-recorder')
        deadline=time.monotonic()+5
        while self.ring.load(16)==0 and self.process.is_alive()and time.monotonic()<deadline:time.sleep(.001)
        if self.ring.load(16)!=1:
            self.close();raise RuntimeError('record_writer_startup')
    def stream(self,name,metadata):
        if type(name)is not str or not 1<=len(name)<=128 or len(self.streams)>=4096:raise ValueError('bounded_named_record_stream_required')
        number=len(self.streams)+1;row=dict(stream=number,name=name,metadata=metadata)
        if not self.offer(0,pickle.dumps(row,protocol=5)):raise RuntimeError('record_stream_registration')
        self.streams.append(row);return number
    def offer(self,number,data):return self.ring.offer(number,data)
    def offer_body_interval(self,number,event):
        from .body_evidence import owned_interval_bytes
        try:
            if (type(number)is not int or not 1<=number<=len(self.streams)or
                    self.streams[number-1]['metadata'].get('producer_normalization')!='owned-body-interval-v1' or
                    type(event)is not dict or event.get('kind')!='guarded_motion_interval'):
                raise ValueError('registered_owned_body_interval_required')
            raw=owned_interval_bytes(event,self.ring.max_payload)
        except (ValueError,TypeError,AttributeError,OverflowError,RecursionError,pickle.PickleError):
            # Account failed normalization admission in the SAME producer
            # sequence/drop receipt; a caller cannot obtain a complete drain.
            return self.ring.offer(BODY_INTERVAL_FLAG,b'')
        return self.ring.offer(number|BODY_INTERVAL_FLAG,raw)
    def healthy(self,now_ns):
        heartbeat=self.ring.load(56)
        # The writer may publish after the caller sampled its cycle start.
        # Compare to a local receipt AFTER the atomic load; retain the writer's
        # original heartbeat time instead of calling that race a future clock.
        observed=max(now_ns,time.monotonic_ns())
        return self.ring.load(16)==1 and self.process.exitcode is None and 0<=observed-heartbeat<=1_000_000_000 and self.ring.dropped==0
    def receipt(self):
        r=self.ring
        return dict(schema='original-stream-recording-v1',offered=r.offered,dropped=r.dropped,reentrant_offers=r.reentrant,producer_sequence=r.sequence,published=r.load(0),consumed=r.load(8),written=r.load(24),compressed_bytes=r.load(32),writer_state=r.load(16),streams=self.streams,process_exit=self.process.exitcode,memory_bytes=HEADER+r.capacity*r.stride)
    def close(self):
        if self.closed:return self.final
        self.closed=True;self.ring.store(40,1);self.process.join(5)
        if self.process.is_alive():self.process.kill();self.process.join(2)
        self.final=self.receipt();self.final['drained']=(self.final['dropped']==0 and self.final['offered']==self.final['producer_sequence']==self.final['published']==self.final['consumed']==self.final['written'] and self.final['writer_state']==4 and self.final['process_exit']==0)
        (self.directory/'producer-result.json').write_text(json.dumps(self.final,indent=2)+'\n');self.ring.close();return self.final

def _sha256_file(path):
    digest=hashlib.sha256()
    with Path(path).open('rb')as source:
        while chunk:=source.read(1024*1024):digest.update(chunk)
    return digest.hexdigest()

def _read_compressed_records(directory):
    """Stream raw or manifest-bound XZ TV2R segments; reject partial/corrupt input."""
    root=Path(directory);partials=sorted(root.glob('*.partial'))
    if partials:raise ValueError('uncommitted_record_segment')
    raw_paths=sorted(root.glob('*.tv2r'));xz_paths=sorted(root.glob('*.tv2r.xz'))
    if raw_paths and xz_paths:raise ValueError('mixed_record_segment_compression')
    paths=xz_paths or raw_paths;compression='xz'if xz_paths else'raw'
    result_path=root/'writer-result.json';manifest=None
    if result_path.exists():
        try:manifest=json.loads(result_path.read_text())
        except (OSError,json.JSONDecodeError)as exc:raise ValueError('record_writer_manifest')from exc
        if type(manifest)is not dict or manifest.get('error')is not None:raise ValueError('incomplete_record_writer')
    if compression=='xz'and manifest is None:raise ValueError('compressed_record_manifest_required')
    if compression=='xz' or (manifest is not None and 'segment_manifest' in manifest):
        try: producer=json.loads((root/'producer-result.json').read_text())
        except (OSError,ValueError) as exc:raise ValueError('complete_original_producer_required')from exc
        counts=[producer.get(k)for k in('offered','producer_sequence','published','consumed','written')]
        if (producer.get('drained')is not True or producer.get('dropped')!=0 or producer.get('process_exit')!=0 or
                producer.get('writer_state')!=4 or any(type(n)is not int or n<0 for n in counts)or
                len(set(counts))!=1 or manifest.get('records')!=counts[0]or manifest.get('last_sequence')!=counts[0]):
            raise ValueError('complete_original_producer_required')

    segment_rows=None
    if manifest is not None and 'segment_manifest'in manifest:
        if manifest.get('compression')!=compression:raise ValueError('record_compression_manifest_mismatch')
        rows=manifest['segment_manifest']
        if type(rows)is not list or any(type(row)is not dict for row in rows):raise ValueError('record_segment_manifest')
        names=[row.get('name')for row in rows]
        if len(set(names))!=len(names)or names!=[path.name for path in paths]:raise ValueError('record_segment_inventory')
        segment_rows={row['name']:row for row in rows}
        for path in paths:
            row=segment_rows[path.name]
            if compression=='xz':
                if path.stat().st_size!=row.get('stored_bytes'):raise ValueError('record_segment_size')
                if _sha256_file(path)!=row.get('file_sha256'):raise ValueError('record_segment_file_hash')
    elif compression=='xz':
        raise ValueError('compressed_record_hash_manifest_required')
    last=0;total_records=0
    for path in paths:
        previous={};segment_count=0;segment_raw_bytes=0
        record_hash=hashlib.sha256();payload_hash=hashlib.sha256()
        source=_open_segment(path,compression)
        segment_first=None;segment_last=None
        try:
            with source:
                while header:=source.read(RECORD.size):
                    if len(header)!=RECORD.size:raise ValueError('truncated_record_header')
                    magic,sequence,stream,size,compressed,crc=RECORD.unpack(header)
                    if magic not in (b'TV2R',b'TV2D')or stream>4096 or sequence<=last or not 0<size<=65536 or not 0<compressed<=131072:raise ValueError('record_header')
                    data=source.read(compressed)
                    if len(data)!=compressed:raise ValueError('truncated_record_payload')
                    decoder=zlib.decompressobj();raw=decoder.decompress(data,size+1)
                    if len(raw)!=size or decoder.unconsumed_tail or decoder.unused_data or not decoder.eof:raise ValueError('record_integrity')
                    if magic==b'TV2D':
                        import numpy as np
                        prior=previous.get(stream)
                        if prior is None or len(prior)!=len(raw)or len(raw)%8:raise ValueError('record_delta_reference')
                        raw=np.bitwise_xor(np.frombuffer(raw,dtype='<u8'),np.frombuffer(prior,dtype='<u8')).tobytes()
                    if zlib.crc32(raw)!=crc:raise ValueError('record_integrity')
                    previous[stream]=raw;last=sequence;segment_last=sequence
                    if segment_first is None:segment_first=sequence
                    total_records+=1;segment_count+=1;segment_raw_bytes+=len(header)+len(data)
                    record_hash.update(header);record_hash.update(data)
                    payload_hash.update(struct.pack('<QII',sequence,stream,len(raw)));payload_hash.update(raw)
                    yield sequence,stream,raw
        except (lzma.LZMAError,EOFError,zlib.error)as exc:
            raise ValueError('compressed_segment_integrity')from exc
        if segment_rows is not None:
            row=segment_rows[path.name]
            if (row.get('records')!=segment_count or row.get('first_sequence')!=segment_first or
                    row.get('last_sequence')!=segment_last or row.get('raw_bytes')!=segment_raw_bytes or
                    row.get('record_sha256')!=record_hash.hexdigest()or row.get('payload_sha256')!=payload_hash.hexdigest()):
                raise ValueError('record_segment_content_hash')
    if manifest is not None and segment_rows is not None:
        if (manifest.get('records')!=total_records or manifest.get('last_sequence')!=last or
                manifest.get('segments')!=len(paths)or manifest.get('bytes')!=sum(p.stat().st_size for p in paths)):
            raise ValueError('record_writer_totals')



def _read_raw_legacy(directory):
    """Offline only. Detect a truncated final block; never invent its payload."""
    last=0
    for path in sorted(Path(directory).glob('*.tv2r')):
        previous={}
        with path.open('rb')as source:
            while header:=source.read(RECORD.size):
                if len(header)!=RECORD.size:raise ValueError('truncated_record_header')
                magic,sequence,stream,size,compressed,crc=RECORD.unpack(header)
                if magic not in (b'TV2R',b'TV2D') or stream>4096 or sequence<=last or not 0<size<=65536 or not 0<compressed<=131072:raise ValueError('record_header')
                data=source.read(compressed)
                if len(data)!=compressed:raise ValueError('truncated_record_payload')
                decoder=zlib.decompressobj();raw=decoder.decompress(data,size+1)
                if len(raw)!=size or decoder.unconsumed_tail or decoder.unused_data or not decoder.eof:raise ValueError('record_integrity')
                if magic==b'TV2D':
                    import numpy as np
                    prior=previous.get(stream)
                    if prior is None or len(prior)!=len(raw)or len(raw)%8:raise ValueError('record_delta_reference')
                    raw=np.bitwise_xor(np.frombuffer(raw,dtype='<u8'),np.frombuffer(prior,dtype='<u8')).tobytes()
                if zlib.crc32(raw)!=crc:raise ValueError('record_integrity')
                previous[stream]=raw
                last=sequence;yield sequence,stream,raw


def read_records(directory):
    root=Path(directory)
    compressed=bool(list(root.glob('*.tv2r.xz'))or list(root.glob('*.tv2r.xz.partial')))
    manifest_path=root/'writer-result.json'
    if manifest_path.exists():
        try:manifest=json.loads(manifest_path.read_text())
        except (OSError,ValueError)as exc:raise ValueError('record_writer_manifest')from exc
        if type(manifest)is not dict:raise ValueError('record_writer_manifest')
        compressed=compressed or manifest.get('compression')=='xz' or 'segment_manifest'in manifest
    if compressed:
        yield from _read_compressed_records(directory)
    else:
        yield from _read_raw_legacy(directory)


def read_closed_chunk(directory,row):
    """Explicit live chunk API; final read_records strictness is unchanged."""
    from .rolling_evidence import checked_path
    path=checked_path(directory,row);compression='xz' if path.name.endswith('.xz') else 'raw'
    previous={};count=rawbytes=0;last=None;record_hash=hashlib.sha256();payload_hash=hashlib.sha256()
    with _open_segment(path,compression) as f:
        while header:=f.read(RECORD.size):
            if len(header)!=RECORD.size:raise ValueError('truncated_record_header')
            magic,sequence,stream,size,n,crc=RECORD.unpack(header)
            if magic not in (b'TV2R',b'TV2D') or stream>4096 or not 0<size<=65536 or not 0<n<=131072:raise ValueError('record_header')
            if sequence!=(row['first_sequence'] if last is None else last+1):raise ValueError('original_record_serial_contiguous')
            data=f.read(n);decoder=zlib.decompressobj();raw=decoder.decompress(data,size+1)
            if len(data)!=n or len(raw)!=size or decoder.unconsumed_tail or decoder.unused_data or not decoder.eof:raise ValueError('record_integrity')
            if magic==b'TV2D':
                import numpy as np
                prior=previous.get(stream)
                if prior is None or len(prior)!=len(raw) or len(raw)%8:raise ValueError('record_delta_reference')
                raw=np.bitwise_xor(np.frombuffer(raw,dtype='<u8'),np.frombuffer(prior,dtype='<u8')).tobytes()
            if zlib.crc32(raw)!=crc:raise ValueError('record_integrity')
            previous[stream]=raw;count+=1;rawbytes+=len(header)+n;last=sequence
            record_hash.update(header+data);payload_hash.update(struct.pack('<QII',sequence,stream,len(raw))+raw)
            yield sequence,stream,raw
    if (count!=row['records'] or last!=row['last_sequence'] or rawbytes!=row['raw_bytes'] or record_hash.hexdigest()!=row['record_sha256'] or payload_hash.hexdigest()!=row['payload_sha256']):raise ValueError('record_segment_content_hash')
