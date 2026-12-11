"""Bounded complete-frame FIFO in one shared allocation, with no feeder.

One producer process, serialized nonblocking writers, one consumer thread.
Head follows the entire immutable frame; tail follows its complete local copy
and decoding. An unread slot is never overwritten. The macOS pipe substitute
serializes all owned readers as well as writers. Trusted local objects only.
"""
import ctypes,multiprocessing as mp,os,pickle,struct,threading,zlib
from multiprocessing.reduction import ForkingPickler
from multiprocessing.shared_memory import SharedMemory
from queue import Empty,Full
from .atomic_queue import AtomicMessageTooLarge
from .shared_slot import _atomics
from .lifetime import ensure_owned_scope,shared_memory_name

HEADER=192
FRAME=struct.Struct('<IQI')
MESSAGE_LIMIT=4096
MAX_MESSAGE_LIMIT=1_048_576+16_384+256

class SharedFrameFifo:
    def __init__(self,capacity,*,message_limit=MESSAGE_LIMIT,shared_endpoints=False):
        ensure_owned_scope()
        if type(capacity)is not int or not 1<=capacity<=1024:raise ValueError('finite_shared_frame_fifo_capacity_required')
        if (type(message_limit)is not int or not MESSAGE_LIMIT<=message_limit<=MAX_MESSAGE_LIMIT
                or capacity*(FRAME.size+message_limit)>134_217_728):raise ValueError('bounded_shared_frame_fifo_bytes_required')
        if type(shared_endpoints) is not bool:raise ValueError('explicit_shared_endpoint_policy_required')
        self.shared_endpoints=shared_endpoints
        self.capacity=capacity;self.message_limit=message_limit;self.stride=FRAME.size+message_limit
        self.creator=os.getpid();self.creator_handle=True;self.closed=False
        self.memory=SharedMemory(name=shared_memory_name(),create=True,size=HEADER+capacity*self.stride)
        self.memory.buf[:HEADER]=bytes(HEADER);context=mp.get_context('spawn')
        self.producer_lock=self.consumer_lock=None
        try:self.producer_lock=context.Lock();self.consumer_lock=context.Lock();self._initialize()
        except BaseException:self.close();raise
    def _initialize(self):
        self.address=ctypes.addressof(ctypes.c_char.from_buffer(self.memory.buf));_,self.load_fn,self.store_fn,check=_atomics()
        if self.address%8 or not check(8,self.address):raise RuntimeError('lock_free_shared_frame_counters_required')
        self.producer=self.consumer=None
    def __getstate__(self):
        return dict(name=self.memory.name,capacity=self.capacity,stride=self.stride,creator=self.creator,message_limit=self.message_limit,
                    producer_lock=self.producer_lock,consumer_lock=self.consumer_lock,shared_endpoints=self.shared_endpoints)
    def __setstate__(self,state):
        self.capacity=state['capacity'];self.stride=state['stride'];self.creator=state['creator'];self.creator_handle=False
        self.producer_lock=state['producer_lock'];self.consumer_lock=state['consumer_lock'];self.message_limit=state.get('message_limit',MESSAGE_LIMIT)
        self.shared_endpoints=state.get('shared_endpoints',False)
        if (type(self.message_limit)is not int or not MESSAGE_LIMIT<=self.message_limit<=MAX_MESSAGE_LIMIT
                or self.stride!=FRAME.size+self.message_limit or not 1<=self.capacity<=1024
                or self.capacity*self.stride>134_217_728):raise ValueError('bounded_shared_frame_fifo_state_required')
        self.memory=SharedMemory(name=state['name']);self.closed=False
        try:self._initialize()
        except BaseException:self.close();raise
    def _load(self,offset):
        if self.closed:raise RuntimeError('shared_frame_fifo_closed')
        return self.load_fn(self.address+offset,5)
    def _store(self,offset,value):
        if self.closed:raise RuntimeError('shared_frame_fifo_closed')
        self.store_fn(self.address+offset,value,5)
    def _claim_producer(self):
        pid=os.getpid()
        if self.producer==pid:return
        if self._load(32)==0:self._store(32,pid)
        if self._load(32)!=pid:raise RuntimeError('shared_frame_fifo_one_producer_process_required')
        self.producer=pid
    def _claim_consumer(self):
        identity=(os.getpid(),threading.get_ident())
        if self.consumer==identity:return
        if not self.consumer_lock.acquire(block=False):raise RuntimeError('concurrent_shared_frame_consumer_claim')
        try:
            if self._load(40)==0:self._store(48,identity[1]);self._store(40,identity[0])
            if (self._load(40),self._load(48))!=identity:raise RuntimeError('shared_frame_fifo_one_consumer_thread_required')
            self.consumer=identity
        finally:self.consumer_lock.release()
    def put_nowait(self,value):
        if self.closed:raise RuntimeError('shared_frame_fifo_closed')
        frozen=bytes(ForkingPickler.dumps(value))
        if len(frozen)>self.message_limit or 4+len(ForkingPickler.dumps(frozen))>self.message_limit:
            raise AtomicMessageTooLarge('shared_frame_fifo_atomic_message_bound')
        if not self.producer_lock.acquire(block=False):raise Full
        try:
            if not self.shared_endpoints:self._claim_producer()
            head,tail=self._load(0),self._load(8)
            if not 0<=tail<=head<(1<<63)-1 or head-tail>self.capacity:raise RuntimeError('shared_frame_fifo_counter_invalid')
            if head-tail==self.capacity:raise Full
            start=HEADER+(head%self.capacity)*self.stride
            self.memory.buf[start:start+FRAME.size]=FRAME.pack(len(frozen),head+1,zlib.crc32(frozen))
            self.memory.buf[start+FRAME.size:start+FRAME.size+len(frozen)]=frozen
            self._store(0,head+1)
        finally:self.producer_lock.release()
    def get_nowait(self):
        if self.closed:raise RuntimeError('shared_frame_fifo_closed')
        if self.shared_endpoints:
            if not self.consumer_lock.acquire(block=False):raise Empty
            try:return self._get_record()
            finally:self.consumer_lock.release()
        self._claim_consumer()
        return self._get_record()

    def _get_record(self):
        tail,head=self._load(8),self._load(0)
        if not 0<=tail<=head<(1<<63)or head-tail>self.capacity:raise RuntimeError('shared_frame_fifo_counter_invalid')
        if tail==head:raise Empty
        start=HEADER+(tail%self.capacity)*self.stride;size,sequence,crc=FRAME.unpack(bytes(self.memory.buf[start:start+FRAME.size]))
        if not 0<size<=self.message_limit or sequence!=tail+1:raise ValueError('shared_frame_fifo_frame_identity')
        frozen=bytes(self.memory.buf[start+FRAME.size:start+FRAME.size+size])
        if zlib.crc32(frozen)!=crc:raise ValueError('shared_frame_fifo_frame_crc')
        value=pickle.loads(frozen);self._store(8,tail+1);return value
    def qsize(self):return min(self.capacity,max(0,self._load(0)-self._load(8)))
    def cancel_join_thread(self):pass
    def receipt(self):
        head,tail=self._load(0),self._load(8)
        if not 0<=tail<=head<(1<<63)or head-tail>self.capacity:raise RuntimeError('shared_frame_fifo_counter_invalid')
        return dict(implementation='single-allocation synchronous owned-producer complete-frame FIFO',capacity=self.capacity,
            max_framed_bytes=self.message_limit,published=head,consumed=tail,pending=head-tail,slot_overwrites=0,
            producer_pid=self._load(32),consumer_pid=self._load(40),consumer_thread=self._load(48),
            memory_bytes=HEADER+self.capacity*self.stride,slot_header_bytes=FRAME.size,
            producer_thread_mode=('nonblocking serialized owned endpoints' if self.shared_endpoints
                                  else 'nonblocking serialized writers in one owned process'))
    def close(self):
        if self.closed:return
        self.closed=True;self.memory.close()
        if os.getpid()==self.creator and self.creator_handle:self.memory.unlink()
        self.producer_lock=self.consumer_lock=None
