from pathlib import Path
import json,multiprocessing as mp,time,zlib
import pytest
from teleop_v2.journal_archive import JournalArchive,read_rows

def publish(ring,rows,ready,finish):
 try:
  for row in rows:
   if not ring.append(row):raise RuntimeError('unexpected_original_drop')
   time.sleep(.003)
  ready.set();finish.wait(5)
 finally:ring.close()

def test_multiple_original_streams_rotate_durably_and_reconcile_without_inline_history(tmp_path):
 archive=JournalArchive(tmp_path/'archive',quota_bytes=1000000,segment_bytes=512,min_free_bytes=0,flush_period_s=.01)
 receipts=[];expected=[]
 try:
  for stream_number in range(3):
   stream,ring=archive.register('original-'+str(stream_number),capacity=32,max_payload=1024);rows=[]
   for i in range(240):
    # This test proves rotation and exact durable readback, not a producer
    # rate. The real 120 Hz source comparison is measured independently.
    if i and i%12==0:
     until=time.monotonic()+2
     while ring.load(8)<i and time.monotonic()<until:time.sleep(.001)
     assert ring.load(8)>=i and archive.healthy()
    row=['original',stream_number,i,'identity-'+str(i)];assert ring.append(row);rows.append(row)
   receipt=archive.seal(stream,source_quiescent=True);assert receipt['complete'];receipts.append(receipt);expected.append(rows)
  assert archive.healthy()
 finally:closed=archive.close()
 assert closed['exit_code']==0 and not closed['forced']
 manifest=json.loads((tmp_path/'archive/manifest.json').read_text());assert len(manifest['segments'])>10 and manifest['error']is None
 for receipt,rows in zip(receipts,expected):assert list(read_rows(receipt,tmp_path/'archive'))==rows


@pytest.mark.parametrize('compression',['raw','xz'])
def test_spawned_native_producer_death_still_drains_every_committed_original(tmp_path,compression):
 archive=JournalArchive(tmp_path/'archive',compression=compression,quota_bytes=1000000,segment_bytes=4096,min_free_bytes=0,flush_period_s=.02);ctx=mp.get_context('spawn');done=ctx.Event();finish=ctx.Event();child=None
 try:
  stream,ring=archive.register('native-originals',capacity=64,max_payload=1024);rows=[['offer',i,i*16666667]for i in range(50)]
  child=ctx.Process(target=publish,args=(ring,rows,done,finish));child.start();assert done.wait(5);child.kill();child.join(2)
  receipt=archive.seal(stream,source_quiescent=True);assert receipt['complete']and receipt['records']==50
 finally:
  if child is not None and child.is_alive():child.kill();child.join(1)
  closed=archive.close()
 assert closed['exit_code']==0 and list(read_rows(receipt,tmp_path/'archive'))==rows


@pytest.mark.parametrize('compression',['raw','xz'])
def test_archive_death_leaves_non_durable_slots_unreleased_and_evidence_incomplete(tmp_path,compression):
 archive=JournalArchive(tmp_path/'archive',compression=compression,quota_bytes=1000000,segment_bytes=4096,min_free_bytes=0,flush_period_s=1,write_delay_s=.05)
 try:
  stream,ring=archive.register('unacknowledged-prefix',capacity=64,max_payload=1024)
  for i in range(40):assert ring.append(['offer',i])
  time.sleep(.08);archive.process.kill();archive.process.join(2)
  assert ring.load(0)==40 and ring.load(8)==0 and not archive.healthy()
  receipt=archive.seal(stream,source_quiescent=True);assert not receipt['complete']
  with pytest.raises(ValueError,match='incomplete'):list(read_rows(receipt,tmp_path/'archive'))
 finally:archive.close()


def test_quota_failure_and_full_queue_are_visible_and_cannot_be_accepted(tmp_path):
 archive=JournalArchive(tmp_path/'archive',quota_bytes=1024,segment_bytes=512,min_free_bytes=0,flush_period_s=.01)
 try:
  stream,ring=archive.register('storage-exhaustion',capacity=64,max_payload=1024)
  for i in range(50):ring.append(['original',i,'different-payload-'+str(i)*30]);time.sleep(.002)
  until=time.monotonic()+2
  while archive.healthy()and time.monotonic()<until:time.sleep(.005)
  assert not archive.healthy();receipt=archive.seal(stream,source_quiescent=True);assert not receipt['complete']
 finally:archive.close()
 assert json.loads((tmp_path/'archive/manifest.json').read_text())['error']=='RuntimeError:journal_storage_exhausted'


def test_terminal_reference_and_segment_tampering_and_wrong_root_reject(tmp_path):
 archive=JournalArchive(tmp_path/'archive',quota_bytes=1000000,segment_bytes=4096,min_free_bytes=0,flush_period_s=.01)
 try:
  stream,ring=archive.register('originals',capacity=16,max_payload=256);assert ring.append(['original',1]);receipt=archive.seal(stream,source_quiescent=True)
 finally:archive.close()
 assert list(read_rows(receipt,tmp_path/'archive'))==[['original',1]]
 with pytest.raises(ValueError,match='root_binding'):list(read_rows(receipt,tmp_path/'other'))
 with pytest.raises(ValueError,match='terminal_binding'):list(read_rows({**receipt,'records':2},tmp_path/'archive'))
 segment=tmp_path/'archive/000000.tv2j';block=bytearray(segment.read_bytes());block[-1]^=1;segment.write_bytes(block)
 with pytest.raises(ValueError,match='segment_hash'):list(read_rows(receipt,tmp_path/'archive'))


def test_source_must_be_quiescent_before_a_terminal_receipt(tmp_path):
 archive=JournalArchive(tmp_path/'archive',quota_bytes=1000000,segment_bytes=4096,min_free_bytes=0)
 try:
  stream,_=archive.register('originals',capacity=16,max_payload=256)
  with pytest.raises(RuntimeError,match='quiescence'):archive.seal(stream,source_quiescent=False)
 finally:archive.close()


def test_invalid_registration_does_not_create_or_break_an_archive_stream(tmp_path):
 archive=JournalArchive(tmp_path/'archive',quota_bytes=1000000,segment_bytes=4096,min_free_bytes=0)
 try:
  for label in(None,'','x'*129):
   with pytest.raises(ValueError,match='label'):archive.register(label)
  assert not archive.rings and archive.healthy()
 finally:archive.close()


def test_background_registration_does_not_publish_unready_health_state(tmp_path,monkeypatch):
 import threading
 archive=JournalArchive(tmp_path/'archive',quota_bytes=1000000,segment_bytes=4096,min_free_bytes=0);entered=threading.Event();release=threading.Event();result=[];original=archive.queue.put_nowait
 def delayed(value):entered.set();release.wait(2);original(value)
 monkeypatch.setattr(archive.queue,'put_nowait',delayed)
 thread=threading.Thread(target=lambda:result.append(archive.register('background-data-rebuild')))
 try:
  thread.start();assert entered.wait(1)
  for _ in range(30):assert archive.healthy();time.sleep(.002)
  release.set();thread.join(3);assert not thread.is_alive()and len(result)==1 and archive.healthy()
  stream,_=result[0];assert archive.seal(stream,source_quiescent=True)['complete']
 finally:release.set();thread.join(3);archive.close()


def test_global_shutdown_does_not_certify_a_source_without_terminal_quiescence(tmp_path):
 archive=JournalArchive(tmp_path/'archive',quota_bytes=1000000,segment_bytes=4096,min_free_bytes=0)
 stream,ring=archive.register('unsealed-originals',capacity=16,max_payload=256);assert ring.append(['original',1]);archive.close()
 manifest=json.loads((tmp_path/'archive/manifest.json').read_text());assert not manifest['streams'][str(stream)]['complete']
 with pytest.raises(RuntimeError,match='closed'):archive.seal(stream,source_quiescent=True)


def test_current_receipt_clock_is_sampled_after_the_atomic_heartbeat_read(monkeypatch):
 from types import SimpleNamespace
 from collections import deque
 import os,threading
 import teleop_v2.journal_archive as module
 clock=[100]
 class Heartbeat:
  @property
  def value(self):clock[0]=110;return 105
 archive=JournalArchive.__new__(JournalArchive);archive.owner=(os.getpid(),threading.get_ident());archive.releases=deque();archive.closed=False;archive.catalog=()
 archive.process=SimpleNamespace(exitcode=None);archive.state=SimpleNamespace(value=1);archive.heartbeat=Heartbeat()
 monkeypatch.setattr(module.time,'monotonic_ns',lambda:clock[0])
 assert archive.healthy()


@pytest.mark.parametrize('capacity',[None,True,32,128,4096])
def test_unqualified_archive_capacity_rejects_before_any_process_or_storage(tmp_path,capacity):
 with pytest.raises(ValueError,match='qualified_journal_ring_capacity'):
  JournalArchive(tmp_path/'must-not-exist',ring_capacity=capacity)
 assert not (tmp_path/'must-not-exist').exists()


@pytest.mark.parametrize('compression',['raw','xz'])
def test_post_overflow_committed_records_drain_but_never_certify_complete_evidence(tmp_path,compression):
 archive=JournalArchive(tmp_path/'archive',compression=compression,quota_bytes=1000000,segment_bytes=4096,min_free_bytes=0)
 try:
  stream,ring=archive.register('witness',capacity=2,max_payload=256)
  # Refusing an oversized original consumes no physical slot but is a loss.
  assert not ring.offer(b'x'*257)
  assert ring.offer(b'next-original')
  receipt=archive.seal(stream,source_quiescent=True)
  assert not receipt['complete']and receipt['counters']['dropped']==1
  assert receipt['counters']['committed']==receipt['counters']['durably_archived']==1
  assert receipt['counters']['first_failure']['reason']=='payload'
  with pytest.raises(ValueError,match='incomplete'):list(read_rows(receipt,tmp_path/'archive'))
 finally:closed=archive.close()
 assert closed['state']==4 and json.loads((tmp_path/'archive/manifest.json').read_text())['error']is None
