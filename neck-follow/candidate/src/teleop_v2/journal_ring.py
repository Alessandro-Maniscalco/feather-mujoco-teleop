"""Bounded original journal. Evidence only, no control authority.

Exactly one producer and one configured archive process per ring. The archive
releases slots only after its durable-write operation, never after copying.
Numeric addresses remain local and are never accepted from network messages.
"""
import ctypes,json,os,struct,threading,time,zlib
from multiprocessing.shared_memory import SharedMemory
from teleop_v2.shared_slot import _atomics
from teleop_v2.lifetime import shared_memory_name
HEADER=192
SLOT=struct.Struct('<IQI')  # byte length, original record sequence, CRC32

class JournalRing:
 def __init__(self,capacity=64,max_payload=8192):
  if type(capacity)is not int or not 2<=capacity<=4096 or type(max_payload)is not int or not 128<=max_payload<=32768:raise ValueError('bounded_journal_ring_required')
  self.capacity,self.max_payload=capacity,max_payload;self.stride=SLOT.size+max_payload
  self.creator=os.getpid();self.creator_handle=True;self.memory=SharedMemory(name=shared_memory_name(),create=True,size=HEADER+capacity*self.stride)
  self.closed=False;self._init();self.memory.buf[:HEADER]=bytes(HEADER)
 def _init(self):
  self.address=ctypes.addressof(ctypes.c_char.from_buffer(self.memory.buf));_,self.load_fn,self.store_fn,check=_atomics()
  if self.address%8 or not check(8,self.address):raise RuntimeError('native_lock_free_journal_counters_required')
  self.writer=None;self.writer_head=0;self.attempts=0;self.reader=None;self.read_cursor=self.load(8);self.ack_cursor=self.read_cursor
 def _offset(self,offset):
  if self.closed:raise RuntimeError('closed_journal')
  if type(offset)is not int or not 0<=offset<=HEADER-8 or offset%8:raise ValueError('journal_header_offset')
 def load(self,offset):
  self._offset(offset);return self.load_fn(self.address+offset,5)
 def store(self,offset,value):
  self._offset(offset);self.store_fn(self.address+offset,value,5)
 def __getstate__(self):return dict(name=self.memory.name,creator=self.creator,capacity=self.capacity,max_payload=self.max_payload,stride=self.stride)
 def __setstate__(self,state):
  self.creator=state['creator'];self.creator_handle=False;self.capacity=state['capacity'];self.max_payload=state['max_payload'];self.stride=state['stride']
  self.memory=SharedMemory(name=state['name']);self.closed=False;self._init()
 def activate_archive(self):
  if self.closed or self.load(16)!=0 or self.load(0)!=0 or self.load(64)!=0:raise RuntimeError('single_fresh_archive_required')
  self.store(64,os.getpid());self.store(16,1)
 def _writer_role(self):
  identity=(os.getpid(),threading.get_ident())
  if self.writer is None:
   if self.load(0)!=0:raise RuntimeError('journal_writer_restart_requires_new_storage')
   self.writer=identity
  if self.writer!=identity or self.load(0)!=self.writer_head:raise RuntimeError('single_original_journal_writer_required')
 def append(self,value):return self.offer(json.dumps(value,separators=(',',':'),allow_nan=False).encode())
 def offer(self,data):
  if self.closed:raise RuntimeError('closed_journal')
  self._writer_role();self.attempts+=1
  head,tail=self.load(0),self.load(8)
  state=self.load(16)
  reason=(1 if type(data)is not bytes or not 0<len(data)<=self.max_payload else
          2 if state!=1 else 3 if self.load(40) else 4 if head-tail>=self.capacity else
          5 if head>=2**63-1 else 0)
  if reason:
   if self.load(128)==0:
    for offset,value in [(136,self.attempts),(144,head),(152,tail),(160,time.monotonic_ns()),
                         (168,len(data)if type(data)is bytes else 0),(176,state)]:self.store(offset,value)
    self.store(128,reason)  # Publish the bounded failure witness last.
   self.store(24,self.load(24)+1);return False
  start=HEADER+(head%self.capacity)*self.stride
  # Slot/durable ACK serials count committed records. Refused attempts have
  # their independent loss counter/witness and can never certify completeness.
  self.memory.buf[start:start+SLOT.size]=SLOT.pack(len(data),head+1,zlib.crc32(data))
  self.memory.buf[start+SLOT.size:start+SLOT.size+len(data)]=data
  self.store(0,head+1);self.writer_head=head+1;return True
 def _reader_role(self):
  identity=(os.getpid(),threading.get_ident())
  if self.closed or self.load(64)!=os.getpid():raise RuntimeError('configured_archive_process_required')
  if self.reader is None:self.reader=identity
  if self.reader!=identity or self.load(8)!=self.ack_cursor:raise RuntimeError('single_journal_archive_reader_required')
 def read_batch(self,maximum=64):
  if type(maximum)is not int or not 1<=maximum<=self.capacity:raise ValueError('bounded_journal_read_required')
  self._reader_role();head=self.load(0);count=min(maximum,head-self.read_cursor)
  if not 0<=head-self.ack_cursor<=self.capacity:raise ValueError('journal_ring_count')
  rows=[]
  for serial in range(self.read_cursor,self.read_cursor+count):
   start=HEADER+(serial%self.capacity)*self.stride;size,sequence,crc=SLOT.unpack(bytes(self.memory.buf[start:start+SLOT.size]))
   if not 0<size<=self.max_payload:raise ValueError('journal_record_length')
   raw=bytes(self.memory.buf[start+SLOT.size:start+SLOT.size+size])
   if sequence!=serial+1:raise ValueError('journal_record_sequence')
   if zlib.crc32(raw)!=crc:raise ValueError('journal_record_crc')
   rows.append((sequence,raw,crc))
  self.read_cursor+=count;return rows
 def acknowledge_durable(self,through):
  self._reader_role()
  if type(through)is not int or not self.ack_cursor<=through<=self.read_cursor:raise ValueError('durable_journal_prefix_required')
  # Caller owns the disk writer and must fsync the complete prefix FIRST.
  # This API can never be reached from the producer process.
  self.store(8,through);self.ack_cursor=through
 def request_end(self):
  if os.getpid()!=self.creator or not self.creator_handle:raise RuntimeError('journal_creator_ends_after_source_quiescence')
  self.store(40,1)
 def counters(self):
  reason=self.load(128)
  failure=None if not reason else dict(reason={1:'payload',2:'archive_state',3:'source_ended',4:'capacity',5:'serial_bound'}[reason],
      attempt=self.load(136),committed=self.load(144),durably_archived=self.load(152),original_ns=self.load(160),payload_bytes=self.load(168),archive_state=self.load(176))
  return dict(committed=self.load(0),durably_archived=self.load(8),dropped=self.load(24),state=self.load(16),end_requested=bool(self.load(40)),archive_pid=self.load(64),health_fault=self.load(80),memory_bytes=HEADER+self.capacity*self.stride,first_failure=failure)
 def close(self):
  if self.closed:return
  self.closed=True;self.memory.close()
  if os.getpid()==self.creator and self.creator_handle:self.memory.unlink()
