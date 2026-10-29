"""FrozenHistory original-stream failure and bounded debug-tail behavior."""
import importlib.util,os,pickle
from pathlib import Path
import pytest
SOURCE=Path(__file__).resolve().parents[1]/'neck-follow/candidate/tools/owner_heap.py'
spec=importlib.util.spec_from_file_location('private_tail_owner_heap',SOURCE)
heap=importlib.util.module_from_spec(spec);spec.loader.exec_module(heap)

class Recorder:
 def __init__(self,results):self.results=iter(results);self.offers=[]
 def stream(self,name,metadata):return 7
 def offer(self,sid,raw):
  self.offers.append((sid,raw));value=next(self.results)
  if isinstance(value,Exception):raise value
  return value

@pytest.fixture
def make_history(monkeypatch):
 def make(results,*,count=2,row_bytes=1024,total_bytes=4096):
  rec=Recorder(results);monkeypatch.setattr(heap,'_history_recorder',rec);monkeypatch.setattr(heap,'_history_recorder_pid',os.getpid())
  return heap.FrozenHistory(max_records=count,max_record_bytes=row_bytes,max_total_bytes=total_bytes),rec
 return make

def test_offer_failure_keeps_latest_exact_row_and_reports_original_loss(make_history):
 h,rec=make_history([True,False]);first={'original_ns':100,'status':'old'};latest={'original_ns':12345678901234567890,'status':'collision'}
 assert h.append(first) is True
 assert h.append(latest) is False
 latest['status']='mutated'
 assert h[-1]=={'original_ns':12345678901234567890,'status':'collision'}
 assert h.receipt()['drops']==1 and h.receipt()['stream_offers']==1
 assert len(rec.offers)==2 and pickle.loads(rec.offers[1][1])==h[-1]
 assert 'incomplete' in h.receipt()['complete_history']

def test_offer_exception_preserves_tail_and_propagates_without_hiding_loss(make_history):
 h,rec=make_history([True,RuntimeError('original recorder failure')]);assert h.append({'original_ns':10})
 with pytest.raises(RuntimeError,match='original recorder failure'):h.append({'original_ns':20})
 assert [x['original_ns'] for x in h]==[10,20] and h.dropped==1 and h.recorded==1

def test_repeated_recorder_failure_still_obeys_count_bytes_and_never_renews_originals(make_history):
 data=[{'original_ns':n,'payload':'x'*8}for n in (1000,2000,3000,4000)];size=len(pickle.dumps(data[0],protocol=5))
 h,rec=make_history([True,False,False,False],count=2,total_bytes=size*2)
 assert [h.append(x)for x in data]==[True,False,False,False]
 assert list(h)==data[-2:] and h.window_replacements==2 and h.dropped==3 and h.recorded==1
 assert len(h)<=h.max_records and h.total_bytes==sum(len(x)for x in h._rows)<=h.max_total_bytes

def test_recovery_does_not_erase_prior_loss_or_rewrite_timestamps(make_history):
 h,rec=make_history([False,True]);assert not h.append({'original_ns':90});assert h.append({'original_ns':91})
 assert [r['original_ns']for r in h]==[90,91] and h.dropped==1 and h.recorded==1
 assert 'incomplete' in h.receipt()['complete_history']

def test_unserializable_or_oversized_row_never_enters_tail_or_original(make_history):
 class Bad:
  def __reduce__(self):raise pickle.PicklingError('bad')
 h,rec=make_history([True],row_bytes=128);assert h.append({'original_ns':5})
 assert not h.append({'original_ns':6,'value':Bad()})
 assert not h.append({'original_ns':7,'value':'x'*1024})
 assert list(h)==[{'original_ns':5}] and len(rec.offers)==1 and h.dropped==2

def test_nonstreaming_full_archive_does_not_evict_or_claim_a_recent_tail(monkeypatch):
 monkeypatch.setattr(heap,'_history_recorder',None);h=heap.FrozenHistory(max_records=1,max_record_bytes=1024,max_total_bytes=2048)
 assert h.append({'original_ns':1}) and not h.append({'original_ns':2})
 assert list(h)==[{'original_ns':1}] and h.dropped==1 and 'complete_history' not in h.receipt()
