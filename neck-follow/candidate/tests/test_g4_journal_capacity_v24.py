"""V24-sized accounting through the existing durable writer; no live owner."""
from pathlib import Path
from queue import Empty
from types import SimpleNamespace as NS
import json,os,stat,time
import pytest
import teleop_v2.journal_archive as archive
from teleop_v2.journal_ring import JournalRing

class Feed:
 def __init__(self,*a):pass
 def guard(self):pass
 def quota(self,quota):return quota
 def commit(self,row):pass
 def close(self,error):pass

@pytest.mark.parametrize('capacity,burst,expected_drops',[(256,315,59),(512,315,0),(512,513,1)])
def test_v24_demand_real_writer_and_capacity_limit(tmp_path,monkeypatch,capacity,burst,expected_drops):
 import teleop_v2.rolling_evidence as rolling
 monkeypatch.setattr(rolling,'Feed',Feed)
 ring=JournalRing(capacity,2048);activate=ring.activate_archive;ack=ring.acknowledge_durable
 clock=[0.];synced=[False];post_offered=[False];acks=[];outcomes=[];events=[];last_counters=[]
 real_sleep=time.sleep;real_now=time.monotonic_ns;delay_ns=[]
 # V24 has 30 copied pending before its sync. The chosen placement of 226
 # offers during fsync is a bounded fixture, not reconstructed arrival timing.
 def populate():
  activate()
  for n in range(30):assert ring.append(['before-sync',n])
 monkeypatch.setattr(ring,'activate_archive',populate)
 actual_fsync=os.fsync
 def fsync(fd):
  if stat.S_ISREG(os.fstat(fd).st_mode) and not synced[0]:
   assert ring.load(0)==30 and ring.load(8)==0
   for n in range(min(226,burst)):outcomes.append(ring.append(['during-fsync',n]))
   assert ring.load(8)==0
   started=real_now();real_sleep(.714313);actual_fsync(fd);delay_ns.append(real_now()-started)
   events.append('fsync');synced[0]=True
  else:actual_fsync(fd)
 monkeypatch.setattr(archive.os,'fsync',fsync)
 def acknowledge(n):
  assert events and events[-1]=='fsync';acks.append(n);ack(n)
 monkeypatch.setattr(ring,'acknowledge_durable',acknowledge)
 original_close=ring.close
 def close():
  if not ring.closed:last_counters.append(ring.counters())
  original_close()
 monkeypatch.setattr(ring,'close',close)
 def sleep(_):
  clock[0]+=.05
  if synced[0] and not post_offered[0]:
   assert ring.load(8)==30
   for n in range(max(0,burst-226)):outcomes.append(ring.append(['after-fsync',n]))
   post_offered[0]=True;ring.request_end()
 monkeypatch.setattr(archive.time,'monotonic',lambda:clock[0]);monkeypatch.setattr(archive.time,'sleep',sleep)
 class Registrations:
  used=False
  def get_nowait(self):
   if self.used:raise Empty
   self.used=True;return 13,'native-control-publish:synthetic-v24',ring
  def close(self):pass
 state=NS(value=0)
 try:
  archive._run(Registrations(),NS(is_set=lambda:post_offered[0]),state,NS(value=0),NS(value=0),str(tmp_path),10**7,8*1024**2,0,.1,0,'xz',str(tmp_path/'rolling'))
 finally:
  if not ring.closed:ring.close()
 m=json.loads((tmp_path/'manifest.json').read_text())
 assert len(outcomes)==burst and outcomes.count(False)==expected_drops
 assert delay_ns and delay_ns[0]>=714_313_000
 print(f'capacity={capacity} burst={burst} dropped={expected_drops} injected_fsync_wall_ns={delay_ns[0]}')
 assert acks and acks[0]==30
 if expected_drops:
  assert m['error']=='ValueError:journal_original_observer_loss' and state.value==3
  assert m['failure']['counters']['first_failure']['reason']=='capacity' and not m['streams']['13']['complete']
  assert m['failure']['counters']['dropped']==expected_drops
 else:
  assert m['error'] is None and state.value==4 and m['streams']['13']['complete']
  ledger=m['streams']['13'];receipt=dict(schema='streamed-original-journal-v1',archive=str(tmp_path),stream=13,records=ledger['records'],bytes=ledger['raw_bytes'],sha256=ledger['sha256'],complete=True)
  rows=list(archive.read_rows(receipt,tmp_path));assert len(rows)==30+burst
  assert rows==[['before-sync',n] for n in range(30)]+[['during-fsync',n] for n in range(226)]+[['after-fsync',n] for n in range(burst-226)]

@pytest.mark.parametrize('rolling,compression',[(None,'raw'),(None,'xz')])
def test_512_rejects_nonrolling_before_creating_storage(tmp_path,rolling,compression):
 with pytest.raises(ValueError,match='qualified_journal_ring_capacity'):
  archive.JournalArchive(tmp_path/'absent',ring_capacity=512,compression=compression,rolling_root=rolling)
 assert not (tmp_path/'absent').exists()

def test_512_actual_archive_registers_and_drains(tmp_path):
 a=archive.JournalArchive(tmp_path/'archive',compression='xz',rolling_root=str(tmp_path/'rolling'),min_free_bytes=0,ring_capacity=512,quota_bytes=10**7)
 try:
  stream,ring=a.register('originals',capacity=a.ring_capacity,max_payload=2048)
  assert ring.capacity==512
  for i in range(100):assert ring.append(['original',i])
  receipt=a.seal(stream,source_quiescent=True);assert receipt['complete'] and receipt['queue_capacity']==512
 finally:closed=a.close()
 assert closed['exit_code']==0 and not closed['forced']
 assert list(archive.read_rows(receipt,tmp_path/'archive'))==[['original',i] for i in range(100)]

def test_512_fsync_failure_never_acks_pending(tmp_path,monkeypatch):
 import teleop_v2.rolling_evidence as rolling
 monkeypatch.setattr(rolling,'Feed',Feed)
 ring=JournalRing(512,2048);activate=ring.activate_archive;acks=[];saved=[];close=ring.close
 def populate():
  activate()
  for n in range(256):assert ring.append(['original',n])
 monkeypatch.setattr(ring,'activate_archive',populate)
 monkeypatch.setattr(ring,'acknowledge_durable',lambda n:acks.append(n))
 def fail(fd):
  if stat.S_ISREG(os.fstat(fd).st_mode):raise OSError('deliberate_fsync_failure')
 monkeypatch.setattr(archive.os,'fsync',fail)
 def capture():
  if not ring.closed:saved.append(ring.counters())
  close()
 monkeypatch.setattr(ring,'close',capture)
 class Registrations:
  used=False
  def get_nowait(self):
   if self.used:raise Empty
   self.used=True;return 13,'native-control-publish:synthetic-v24',ring
  def close(self):pass
 state=NS(value=0)
 try:archive._run(Registrations(),NS(is_set=lambda:False),state,NS(value=0),NS(value=0),str(tmp_path),10**7,8*1024**2,0,1,0,'xz',str(tmp_path/'rolling'))
 finally:
  if not ring.closed:ring.close()
 m=json.loads((tmp_path/'manifest.json').read_text())
 assert state.value==3 and m['error']=='OSError:deliberate_fsync_failure' and not acks
 assert saved[-1]['committed']==256 and saved[-1]['durably_archived']==0 and not m['streams']['13']['complete']
