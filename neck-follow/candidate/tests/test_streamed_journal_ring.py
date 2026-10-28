import multiprocessing as mp,os,pickle,threading,time
from pathlib import Path
import pytest
from teleop_v2.journal_ring import JournalRing,HEADER,SLOT

def test_copying_does_not_release_unpersisted_slots_and_repeated_wraps_preserve_originals():
 ring=JournalRing(4,1024)
 try:
  ring.activate_archive();original=[];read=[]
  for batch in range(80):
   for i in range(4):
    raw=f'original-{batch}-{i}'.encode();original.append(raw);assert ring.offer(raw)
   rows=ring.read_batch(4);read.extend(x[1]for x in rows)
   # A copy is not a durability ACK. Slots remain occupied until persistence.
   assert ring.load(0)-ring.load(8)==4
   ring.acknowledge_durable(rows[-1][0])
  assert read==original and ring.counters()['committed']==320 and ring.counters()['dropped']==0
 finally:ring.close()

def test_full_ring_never_overwrites_unacknowledged_originals():
 ring=JournalRing(2,256)
 try:
  ring.activate_archive();assert ring.offer(b'first')and ring.offer(b'second')
  assert not ring.offer(b'overflow');assert ring.load(24)==1
  assert [x[1]for x in ring.read_batch(2)]==[b'first',b'second']
 finally:ring.close()

@pytest.mark.parametrize('bad',['length','crc','sequence'])
def test_corrupt_or_partial_committed_record_fails_closed(bad):
 ring=JournalRing(2,256)
 try:
  ring.activate_archive();assert ring.offer(b'original');size,seq,crc=SLOT.unpack(bytes(ring.memory.buf[HEADER:HEADER+SLOT.size]))
  if bad=='length':size=257
  elif bad=='crc':crc^=1
  else:seq+=1
  ring.memory.buf[HEADER:HEADER+SLOT.size]=SLOT.pack(size,seq,crc)
  with pytest.raises(ValueError):ring.read_batch(2)
  assert ring.load(8)==0
 finally:ring.close()

def test_partial_unpublished_tail_is_never_read_or_acked():
 ring=JournalRing(2,256)
 try:
  ring.activate_archive();assert ring.offer(b'committed');start=HEADER+ring.stride
  ring.memory.buf[start:start+8]=b'partial!'
  assert [x[1]for x in ring.read_batch(2)]==[b'committed']
  with pytest.raises(ValueError):ring.acknowledge_durable(2)
 finally:ring.close()

def test_wrong_writer_thread_restart_and_invalid_ack_are_rejected():
 ring=JournalRing(2,256);copy=None
 try:
  ring.activate_archive();assert ring.offer(b'original');errors=[]
  def foreign():
   try:ring.offer(b'foreign')
   except RuntimeError as error:errors.append(str(error))
  thread=threading.Thread(target=foreign);thread.start();thread.join(1);assert errors==['single_original_journal_writer_required']
  copy=pickle.loads(pickle.dumps(ring))
  with pytest.raises(RuntimeError,match='writer_restart'):copy.offer(b'restart')
  with pytest.raises(ValueError):ring.acknowledge_durable(1)
 finally:
  if copy is not None:
   # Only the original creator owns unlink. This local deserialization is a
   # test of restart checks, not a second resource creator.
   copy.close()
  ring.close()

def producer(ring,started,release):
 try:
  assert ring.offer(b'first');started.set();release.wait(5)
  ring.offer(b'second')
 finally:ring.close()

def test_spawned_producer_death_preserves_committed_unacked_prefix_and_creator_ownership():
 ring=JournalRing(4,256);ctx=mp.get_context('spawn');started=ctx.Event();release=ctx.Event();child=None
 try:
  ring.activate_archive();child=ctx.Process(target=producer,args=(ring,started,release));child.start();assert started.wait(4)
  child.kill();child.join(2);assert child.exitcode!=0
  assert [x[1]for x in ring.read_batch(4)]==[b'first'];assert ring.load(8)==0
  ring.acknowledge_durable(1);assert ring.counters()['durably_archived']==1
 finally:
  if child is not None and child.is_alive():child.kill();child.join(2)
  ring.close()

def test_closed_or_invalid_header_access_cannot_dereference_released_memory():
 ring=JournalRing(2,256)
 try:
  for offset in(-8,1,HEADER,True):
   with pytest.raises(ValueError):ring.load(offset)
   with pytest.raises(ValueError):ring.store(offset,0)
 finally:ring.close()
 for call in(lambda:ring.load(0),lambda:ring.store(0,1),ring.counters):
  with pytest.raises(RuntimeError,match='closed_journal'):call()


def test_refused_attempt_does_not_corrupt_the_next_committed_prefix_and_keeps_first_failure():
 ring=JournalRing(2,256)
 try:
  ring.activate_archive();assert ring.offer(b'original-one')and ring.offer(b'original-two')
  assert not ring.offer(b'original-three-refused')
  witness=ring.counters()['first_failure']
  assert witness['reason']=='capacity'and witness['attempt']==3
  assert witness['committed']==2 and witness['durably_archived']==0 and witness['original_ns']>0
  original=ring.read_batch(2);ring.acknowledge_durable(original[-1][0])
  assert ring.offer(b'original-four')
  assert ring.read_batch(2)==[(3,b'original-four',__import__('zlib').crc32(b'original-four'))]
  ring.acknowledge_durable(3)
  assert ring.counters()['dropped']==1 and ring.counters()['first_failure']==witness
 finally:ring.close()
