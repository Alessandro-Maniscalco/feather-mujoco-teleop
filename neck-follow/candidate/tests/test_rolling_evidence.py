"""Prospective retention qualification; synthetic originals supply no motion claim."""
import hashlib,json,os,pickle,time
from pathlib import Path
import pytest
import teleop_v2.rolling_evidence as rolling
from teleop_v2.stream_recording import StreamingRecorder,read_closed_chunk,read_records
from teleop_v2.journal_archive import JournalArchive,ClosedJournalReader,read_rows

def validator(root):
 root.mkdir(exist_ok=True);rolling.atomic(root/'validator.json',dict(original_ns=time.monotonic_ns()))

def paced(r,stream,raw):
 deadline=time.monotonic()+3
 while r.ring.load(0)-r.ring.load(8)>=r.ring.capacity and time.monotonic()<deadline:time.sleep(.001)
 assert r.offer(stream,raw)

def test_owner_closed_chunks_are_readable_live_and_final_reader_stays_strict(tmp_path):
 root=tmp_path/'rolling';validator(root)
 r=StreamingRecorder(tmp_path/'owner',capacity=8,max_payload=4096,quota_bytes=2**20,min_free_bytes=1,segment_bytes=2048,compression='xz',rolling_root=root)
 original=[]
 try:
  sid=r.stream('original',{})
  for i in range(40):
   raw=pickle.dumps(dict(source_ns=2**60+i,original=os.urandom(1024)),protocol=5);paced(r,sid,raw);original.append(raw)
  deadline=time.monotonic()+3
  while not list(rolling.chunks(root,'owner')) and time.monotonic()<deadline:time.sleep(.001)
  first=next(rolling.chunks(root,'owner'));assert list(read_closed_chunk(r.directory,first))
  assert r.process.is_alive()
  with pytest.raises(ValueError):list(read_records(r.directory))
  assert r.close()['drained']
  rows=[row for chunk in rolling.chunks(root,'owner') for row in read_closed_chunk(r.directory,chunk)]
  assert [raw for _,stream,raw in rows if stream==sid]==original
  assert rows==list(read_records(r.directory))
 finally:r.close()

@pytest.mark.parametrize('mutation',['corrupt','missing','sequence'])
def test_owner_live_integrity_rejects_corrupt_missing_or_sequence(tmp_path,mutation):
 root=tmp_path/'rolling';validator(root)
 r=StreamingRecorder(tmp_path/'owner',capacity=8,max_payload=4096,quota_bytes=2**20,min_free_bytes=1,segment_bytes=2048,compression='xz',rolling_root=root)
 sid=r.stream('original',{});paced(r,sid,b'original'*100);assert r.close()['drained']
 row=next(rolling.chunks(root,'owner'));path=r.directory/row['name']
 if mutation=='missing':path.unlink()
 elif mutation=='corrupt':path.write_bytes(path.read_bytes()[:-1]+b'!')
 else:row['first_sequence']+=1
 with pytest.raises((ValueError,FileNotFoundError)):list(read_closed_chunk(r.directory,row))

def test_journal_live_chunks_validate_all_streams_and_match_terminal_hashes(tmp_path):
 root=tmp_path/'rolling';validator(root)
 archive=JournalArchive(tmp_path/'journal',quota_bytes=2**20,segment_bytes=500,min_free_bytes=0,compression='xz',rolling_root=root)
 receipts=[]
 try:
  for label in ('source-one','source-two'):
   sid,ring=archive.register(label,capacity=64,max_payload=2048)
   for i in range(12):assert ring.append([label,i,list(range(128))])
   receipts.append(archive.seal(sid,source_quiescent=True))
 finally:closed=archive.close()
 assert closed['state']==4
 reader=ClosedJournalReader();rows=list(rolling.chunks(root,'journal'));assert len(rows)>1
 for row in rows:reader.consume(archive.root,row)
 manifest=rolling.load(archive.root/'manifest.json');assert reader.finish(manifest)['records']==24
 assert [len(list(read_rows(receipt,archive.root))) for receipt in receipts]==[12,12]
 manifest['streams']['1']['source_health_fault']=1
 with pytest.raises(ValueError,match='producer_drain'):reader.finish(manifest)

class Fixture:
 def __init__(self,path,monkeypatch):
  self.now=200_000_000_000;monkeypatch.setattr(rolling.time,'monotonic_ns',lambda:self.now)
  self.root=path/'rolling';self.dirs={s:path/s for s in rolling.STREAMS}
  for p in self.dirs.values():p.mkdir()
  self.join=rolling.JoinedEvidence(self.root,self.dirs,{'source':'exact','criteria':'exact'})
  self.feeds={s:rolling.Feed(self.dirs[s],self.root,s) for s in rolling.STREAMS}
 def add(self,offset):
  self.now+=offset
  for s,feed in self.feeds.items():
   self.join.heartbeat();name=f'{feed.index:06d}.raw';p=self.dirs[s]/name;p.write_bytes((s+str(feed.index)).encode())
   feed.commit(dict(name=name,bytes=p.stat().st_size,sha256=rolling.sha(p)))
   row=list(rolling.chunks(self.root,s))[-1];self.join.accept(s,row)
 def checkpoint(self,windows=None):return self.join.checkpoint({s:self.feeds[s].index for s in rolling.STREAMS},windows or [],quality_ns=self.now,counter_frontier_ns=self.now,observer_counters={k:0 for k in rolling.COUNTER_KEYS})

def test_joined_durable_checkpoint_precedes_60s_rollover_and_summary_audits(tmp_path,monkeypatch):
 f=Fixture(tmp_path,monkeypatch);f.add(0);assert f.checkpoint()
 f.add(30_000_000_000);f.checkpoint([dict(index=0,checks={'existing_oracle':True})])
 f.add(31_000_000_000);f.checkpoint([dict(index=1,checks={'existing_oracle':True})])
 assert all(not (p/'000000.raw').exists() and (p/'000001.raw').exists() and (p/'000002.raw').exists() for p in f.dirs.values())
 head=rolling.load(f.root/'checkpoint.json')
 rolling.atomic(f.root/'close.json',dict(schema='rolling-evidence-close-v1',complete=True,checkpoint=head,observer_counters={k:0 for k in rolling.COUNTER_KEYS},chunks=f.join.indices))
 assert rolling.read_summary(f.root,f.join.binding)['windows']==2
 report=f.root/head['file'];value=rolling.load(report);del value['counts']['journal'];rolling.atomic(report,value)
 with pytest.raises(ValueError,match='counts'):rolling.read_summary(f.root,f.join.binding)

@pytest.mark.parametrize('failure',['validator_lag','freeze','negative_window','summary_bound'])
def test_failures_preserve_retained_chunks_and_never_evict_unchecked(tmp_path,monkeypatch,failure):
 f=Fixture(tmp_path,monkeypatch);f.add(0);f.checkpoint();original={p:p.read_bytes() for d in f.dirs.values() for p in d.iterdir()}
 if failure=='validator_lag':
  f.now+=11_000_000_000
  with pytest.raises(RuntimeError,match='validator_stalled'):f.feeds['owner'].guard()
 elif failure=='freeze':
  rolling.freeze(f.root,'independent numerical validation failure')
  with pytest.raises(RuntimeError,match='frozen'):f.checkpoint()
 elif failure=='negative_window':
  with pytest.raises(ValueError,match='online_window'):f.checkpoint([dict(index=0,checks={'original_numeric':False})])
 else:
  monkeypatch.setattr(rolling,'SUMMARY_CAP',1)
  with pytest.raises(RuntimeError,match='summary_bound'):f.checkpoint()
 assert all(p.read_bytes()==raw for p,raw in original.items())

@pytest.mark.parametrize('bad',[{},dict(owner=True,journal=0,browser=0),dict(owner=0,journal=0,browser='0')])
def test_typed_summary_counts_reject_missing_boolean_and_string(tmp_path,monkeypatch,bad):
 f=Fixture(tmp_path,monkeypatch);f.add(0)
 with pytest.raises(ValueError,match='typed_rolling_counts'):f.join.checkpoint(bad,[],observer_counters={k:0 for k in rolling.COUNTER_KEYS})

def test_restart_does_not_silently_resume_or_overwrite_checkpoint(tmp_path,monkeypatch):
 f=Fixture(tmp_path,monkeypatch);f.add(0);f.checkpoint()
 with pytest.raises(ValueError,match='new_run'):rolling.JoinedEvidence(f.root,f.dirs,f.join.binding)


def test_quality_validation_lag_prevents_eviction_despite_advancing_chunks(tmp_path,monkeypatch):
 f=Fixture(tmp_path,monkeypatch);f.add(0)
 f.join.checkpoint({s:1 for s in rolling.STREAMS},[],quality_ns=None,observer_counters={k:0 for k in rolling.COUNTER_KEYS})
 f.add(90_000_000_000)
 f.join.checkpoint({s:2 for s in rolling.STREAMS},[],quality_ns=None,observer_counters={k:0 for k in rolling.COUNTER_KEYS})
 assert all((d/'000000.raw').exists() for d in f.dirs.values())
 with pytest.raises(ValueError,match='online_window'):
  f.join.checkpoint({s:2 for s in rolling.STREAMS},[dict(index=0,checks={'original_motion_quality':False})],quality_ns=f.now,observer_counters={k:0 for k in rolling.COUNTER_KEYS})
 assert all((d/'000000.raw').exists() for d in f.dirs.values())


@pytest.mark.parametrize('mutation',['missing','boolean','nonzero'])
def test_typed_observer_counters_are_required_before_any_eviction(tmp_path,monkeypatch,mutation):
 f=Fixture(tmp_path,monkeypatch);f.add(0);c={k:0 for k in rolling.COUNTER_KEYS}
 if mutation=='missing':del c['owner_history_drops']
 elif mutation=='boolean':c['owner_history_drops']=False
 else:c['gateway_feedback_trace_failures']=1
 with pytest.raises(ValueError,match='typed_zero_observer_counters'):
  f.join.checkpoint({s:1 for s in rolling.STREAMS},[],observer_counters=c)
 assert all((d/'000000.raw').exists() for d in f.dirs.values())


def test_unknown_counter_coverage_keeps_raw_even_after_passing_quality(tmp_path,monkeypatch):
 f=Fixture(tmp_path,monkeypatch);f.add(0);f.checkpoint()
 f.add(90_000_000_000)
 f.join.checkpoint({s:2 for s in rolling.STREAMS},[],quality_ns=f.now,counter_frontier_ns=None,observer_counters={k:0 for k in rolling.COUNTER_KEYS})
 assert all((d/'000000.raw').exists() for d in f.dirs.values())


def test_producer_freeze_during_durable_checkpoint_prevents_subsequent_eviction(tmp_path,monkeypatch):
 f=Fixture(tmp_path,monkeypatch);f.add(0);f.checkpoint();f.add(90_000_000_000)
 originals={p:p.read_bytes() for d in f.dirs.values() for p in d.iterdir()}
 original_atomic=rolling.atomic
 def freeze_after_checkpoint_head(path,value):
  original_atomic(path,value)
  if Path(path).name=='checkpoint.json':rolling.freeze(f.root,'original_producer_failure_during_commit')
 monkeypatch.setattr(rolling,'atomic',freeze_after_checkpoint_head)
 with pytest.raises(RuntimeError,match='frozen'):f.checkpoint()
 assert all(p.read_bytes()==raw for p,raw in originals.items())
 assert rolling.load(f.root/'failure.json')['reason']=='original_producer_failure_during_commit'


def test_foreign_process_freeze_serializes_with_retention_and_keeps_first_cause(tmp_path):
 import subprocess,sys
 root=tmp_path/'rolling';root.mkdir()
 env=dict(os.environ,PYTHONPATH=str(Path(rolling.__file__).resolve().parents[1]))
 code="from pathlib import Path;from teleop_v2.rolling_evidence import freeze;import sys;p=Path(sys.argv[1]);(p/'requesting').write_text('original');freeze(p,'foreign_original_failure')"
 child=None
 try:
  with rolling.retention_lock(root):
   child=subprocess.Popen([sys.executable,'-B','-c',code,str(root)],env=env)
   deadline=time.monotonic()+2
   while not (root/'requesting').exists() and time.monotonic()<deadline:time.sleep(.001)
   assert (root/'requesting').exists()
   assert child.poll() is None and not (root/'failure.json').exists()
  assert child.wait(timeout=2)==0
  rolling.freeze(root,'later_failure_must_not_replace_original')
  assert rolling.load(root/'failure.json')['reason']=='foreign_original_failure'
 finally:
  if child is not None and child.poll() is None:child.kill();child.wait(timeout=2)
