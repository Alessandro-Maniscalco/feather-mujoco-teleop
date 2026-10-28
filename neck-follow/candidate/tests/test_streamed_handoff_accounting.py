"""The streaming schema preserves the full original finite-journal oracle."""
from pathlib import Path
import copy,sys
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from handoff_accounting import reconcile_endpoint
from teleop_v2 import journal_retention as retention
from teleop_v2.journal_archive import JournalArchive
from teleop_v2.audited_latest import AuditedLatestSlot,STREAMED_SCHEMA,SCHEMA
from test_audited_latest import pose,decoded
from test_handoff_accounting import receipt as legacy_receipt

@pytest.fixture
def archive(tmp_path,monkeypatch):
 a=JournalArchive(tmp_path/'archive',min_free_bytes=0,segment_bytes=2048,flush_period_s=.01)
 monkeypatch.setattr(retention,'_active',a)
 try:yield a
 finally:a.close()

def recorded(endpoint):
 kind='decoded'if endpoint=='decoded'else'pose-wire'if endpoint.startswith('send_')else'pose-event';slot=AuditedLatestSlot(endpoint,kind)
 def value(i):return decoded(i,i*100)if kind=='decoded'else pose(i,side=endpoint.rsplit('_',1)[1],event=kind=='pose-event')
 try:
  slot.put_nowait(value(31));slot.put_nowait(value(32));slot.get_nowait();slot.put_nowait(value(33));return slot.evidence()
 finally:slot.close()

@pytest.mark.parametrize('endpoint',['send_left','send_right','received_left','received_right','decoded'])
def test_streamed_originals_preserve_exact_identity_and_replacement_decisions(archive,endpoint,monkeypatch):
 with monkeypatch.context()as m:
  m.setattr(retention,'_active',None);old=legacy_receipt(endpoint)
 value=recorded(endpoint);assert value['schema']==STREAMED_SCHEMA and 'rows'not in value['producer'];archive.close()
 before=reconcile_endpoint(old,endpoint);after=reconcile_endpoint(value,endpoint,archive_root=archive.root)
 for field in('publications','copies','raw_overwrites','filtered','last_pending_retired_at_owned_close'):assert before[field]==after[field]
 for a,b in zip(before['publication_records'],after['publication_records']):
  for field in('sequence','original_ns','fingerprint','context','binding'):assert a[field]==b[field]

@pytest.mark.parametrize('attack',['source_drop','unacked_prefix','wrong_hash','wrong_policy','wrong_schema','bad_queue','wrong_root','missing_root'])
def test_incomplete_forged_or_mixed_streaming_evidence_never_qualifies(archive,attack):
 value=copy.deepcopy(recorded('received_left'));archive.close();root=archive.root
 if attack=='source_drop':value['producer']['counters']['dropped']=1
 elif attack=='unacked_prefix':value['consumer']['counters']['durably_archived']-=1
 elif attack=='wrong_hash':value['producer']['sha256']='0'*64
 elif attack=='wrong_policy':value['retention_policy']='unaccounted'
 elif attack=='wrong_schema':value['schema']=SCHEMA
 elif attack=='bad_queue':value['producer']['queue_capacity']=True
 elif attack=='wrong_root':root=root/'other'
 else:root=None
 with pytest.raises(ValueError):reconcile_endpoint(value,'received_left',archive_root=root)

def test_sealed_mappings_are_reclaimed_by_owner_not_background_threads(archive):
 import threading
 value=recorded('send_left');rings=list(archive.rings.values());assert not any(r.closed for r in rings)
 # close() queued retirement; owner health polling safely reclaims mappings.
 assert archive.healthy()and all(r.closed for r in rings)
 errors=[]
 def foreign():
  try:archive.poll_releases()
  except RuntimeError as e:errors.append(str(e))
 thread=threading.Thread(target=foreign);thread.start();thread.join(1)
 assert errors==['journal_archive_owner_poll_required']
 archive.close();assert reconcile_endpoint(value,'send_left',archive_root=archive.root)['publications']==3
