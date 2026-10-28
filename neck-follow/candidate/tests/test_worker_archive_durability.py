"""Production recorder durability, finite slow-sink behavior and partial input."""
import functools,json,multiprocessing as mp,os,signal,time
from pathlib import Path
import pytest
import teleop_v2.worker_archive as archive_module
from teleop_v2.shared_slot import SharedFlag,AtomicValue
from teleop_v2.worker_archive import WorkerArchive
from teleop_v2.workers import LatestWorker,Job


def until(fn,seconds=5):
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  result=fn()
  if result:return result
  time.sleep(.001)
 raise TimeoutError('bounded_fixture_timeout')

def metadata():
 return {'identity':'one','slot_version':2,'previous_version':0,'previous_identity':None,'replaced_before_ack':False,'overwrite_total':0}

def hooked_record(go,starts,releases,count,fail_at,*args):
 target=archive_module._record
 assert go.wait(3)
 original=os.fsync
 def sync(fd):
  if os.readlink('/proc/self/fd/'+str(fd)).endswith('.bin'):
   index=count.value;count.value=index+1
   if index<len(starts):starts[index].set();assert releases[index].wait(3)
   if index+1==fail_at:raise OSError('injected_sync_failure')
  return original(fd)
 os.fsync=sync
 try:target(*args)
 finally:os.fsync=original


def construct(tmp_path,monkeypatch,fail_at=0,blocked=True):
 go=SharedFlag();starts=[SharedFlag(),SharedFlag()];releases=[SharedFlag(),SharedFlag()];count=AtomicValue(0)
 if not blocked:
  for flag in releases:flag.set()
 monkeypatch.setattr(archive_module,'_record',functools.partial(hooked_record,go,starts,releases,count,fail_at))
 archive=WorkerArchive(tmp_path/'archive')
 return archive,go,starts,releases,count


def seed(archive,kinds=('accepted','job','result')):
 if 'accepted'in kinds:assert archive.accepted_publisher().offer(1,'accepted_job',b'job',metadata())
 if 'job'in kinds:assert archive.publisher().offer(1,'job',b'job',{'identity':'one'})
 if 'result'in kinds:assert archive.publisher().offer(1,'result',b'result',{'identity':'one'})


def test_ack_waits_until_every_dirty_stream_sync_and_close_flushes_below8(tmp_path,monkeypatch):
 archive,go,starts,releases,count=construct(tmp_path,monkeypatch)
 try:
  seed(archive);go.set();assert starts[0].wait(2)
  assert all(row['processed'].value==0 for row in archive.counts)
  releases[0].set();assert starts[1].wait(2)
  assert all(row['processed'].value==0 for row in archive.counts)
  releases[1].set();until(lambda:archive.processed.value==2 and archive.counts[1]['processed'].value==1)
  receipt=archive.close();assert receipt['complete']
 finally:
  for flag in releases:flag.set()
  archive.close()


@pytest.mark.parametrize('fail_at',[1,2])
def test_failed_sync_never_advances_durable_counters(tmp_path,monkeypatch,fail_at):
 archive,go,starts,releases,count=construct(tmp_path,monkeypatch,fail_at,False)
 try:
  seed(archive);go.set();until(lambda:archive.health.value<0)
  assert all(row['processed'].value==row['retained'].value==0 for row in archive.counts)
  receipt=archive.close();assert not receipt['complete'] and 'injected_sync_failure' in receipt['failure']
 finally:archive.close()


def test_default_retains_half_second_50hz_burst_without_premature_durability(tmp_path,monkeypatch):
 archive,go,starts,releases,count=construct(tmp_path,monkeypatch)
 try:
  seed(archive);go.set();assert starts[0].wait(2)
  began=time.monotonic_ns()
  for i in range(25):
   time.sleep(max(0.,(began+i*20_000_000-time.monotonic_ns())/1e9))
   serial=i+2;identity=f'burst:{serial}'
   meta={'identity':identity,'slot_version':2*serial,'previous_version':2*(serial-1),
         'previous_identity':'one' if serial==2 else f'burst:{serial-1}',
         'replaced_before_ack':False,'overwrite_total':0}
   assert archive.accepted_publisher().offer(serial,'accepted_job',b'job',meta)
   assert archive.publisher().offer(serial,'job',b'job',{'identity':identity})
   assert archive.publisher().offer(serial,'result',b'result',{'identity':identity})
  time.sleep(max(0.,(began+500_000_000-time.monotonic_ns())/1e9))
  assert all(row['processed'].value==0 for row in archive.counts)
  for flag in releases:flag.set()
  until(lambda:archive.processed.value==52 and archive.counts[1]['processed'].value==26)
  receipt=archive.close();assert receipt['complete']
  summary=json.loads((tmp_path/'archive/recorder.json').read_text())
  assert summary['durability']['sync_calls']>0
  assert summary['durability']['max_flush_and_sync_ns']>=500_000_000
 finally:
  for flag in releases:flag.set()
  archive.close()


@pytest.mark.parametrize('kinds,expected',[ (('accepted',),1),(('job',),1),(('result',),1),(('accepted','job'),2)])
def test_only_dirty_streams_are_synced_with_partial_producers(tmp_path,monkeypatch,kinds,expected):
 archive,go,starts,releases,count=construct(tmp_path,monkeypatch,blocked=False)
 try:
  seed(archive,kinds);go.set();until(lambda:sum(row['processed'].value for row in archive.counts)==len(kinds))
  assert count.value==expected
  receipt=archive.close();assert not receipt['complete']
 finally:archive.close()


def echo_factory():return lambda payload:payload


def test_stopped_recorder_drops_explicitly_without_blocking_owner_or_worker(tmp_path,monkeypatch):
 worker=LatestWorker(echo_factory,archive_dir=tmp_path/'stopped',archive_options={'capacity':2});closed=False
 try:
  assert worker.ready.wait(5);until(lambda:worker.archive.health.value==1)
  fd=os.pidfd_open(worker.archive.process.pid)
  try:signal.pidfd_send_signal(fd,signal.SIGSTOP)
  finally:os.close(fd)
  until(lambda:Path(f'/proc/{worker.archive.process.pid}/stat').read_text().rsplit(')',1)[1].split()[0]=='T')
  timings=[]
  for n in range(8):
   before=time.monotonic_ns();assert worker.submit(Job(str(n),time.monotonic_ns()+1_000_000_000,n));timings.append(time.monotonic_ns()-before)
   assert until(worker.poll).payload==n
  assert worker.archive.counts[1]['offer_drops'].value==6
  before=time.monotonic_ns();receipt=worker.close();closed=True
  assert time.monotonic_ns()-before<1_000_000_000 and max(timings)<10_000_000
  assert receipt['archive']['forced'] and not receipt['archive']['complete']
 finally:
  if not closed:worker.close()


def test_orderly_close_flushes_partial_dirty_batch_without_waiting_idle_deadline(tmp_path,monkeypatch):
 archive,go,starts,releases,count=construct(tmp_path,monkeypatch,blocked=False)
 try:
  seed(archive);go.set()
  receipt=archive.close();assert receipt['complete'] and count.value==2
 finally:archive.close()


def test_continuous_low_rate_flushes_at20ms_idle_without_requiring8records(tmp_path,monkeypatch):
 worker=LatestWorker(echo_factory,archive_dir=tmp_path/'lowrate');closed=False
 try:
  assert worker.ready.wait(5)
  for n in range(4):
   assert worker.submit(Job(str(n),time.monotonic_ns()+1_000_000_000,n));assert until(worker.poll).payload==n
   until(lambda:worker.archive.processed.value==2*(n+1))
   assert worker.archive.counts[1]['processed'].value==n+1
   time.sleep(.01)
  receipt=worker.close();closed=True;assert receipt['archive']['complete']
 finally:
  if not closed:worker.close()
