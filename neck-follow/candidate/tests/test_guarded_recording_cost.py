"""Original fault-tail regression and exact conversion/sanitization boundaries."""
from pathlib import Path
from collections import deque
import copy,hashlib,importlib.util,json,os,pickle,sys
import numpy as np
import pytest
ROOT=next(parent for parent in Path(__file__).resolve().parents if(parent/'operator-app/body_recording.py').is_file())
sys.path[:0]=[str(ROOT/'operator-app')]
app=Path(os.environ.get('TELEOP_RECORDING_TEST_APP_ROOT',ROOT/'operator-app'))
spec=importlib.util.spec_from_file_location('recording_cost_selected',app/'body_recording.py');selected=importlib.util.module_from_spec(spec);spec.loader.exec_module(selected)
from teleop_v2.diagnostics import sanitized
from teleop_v2.motion import JointState
from teleop_v2.plant import Observation
from test_diagnostics_encoding import memory_sink
FIXTURE=Path(__file__).parent/'fixtures/recording-originals-v1.json'
def original_fixture():
 assert hashlib.sha256(FIXTURE.read_bytes()).hexdigest()=='c74b7b90c2a2253e4b453933ffce5db66f16ea2ac709d98db0f304ded80117f7'
 return json.loads(FIXTURE.read_text())
def producer_event(value):
 e=copy.deepcopy(value)
 for key in('current_body','next_body','current_wheels','next_wheels','body_reference','wheel_reference'):
  if key in e:e[key]=JointState.create(**e[key])
 if e.get('kind')=='body_fault':
  o=e['measured'];o={k:(np.array(v)if isinstance(v,list)else v)for k,v in o.items()};o['wrists']={k:tuple(np.array(a)for a in pair)for k,pair in o['wrists'].items()};e['measured']=Observation(**o)
 return e
class Recorder:
 def __init__(self):self.rows=[];self.available=True
 def offer(self,stream,data):self.rows.append((stream,data));return self.available

def trace(tail=0):
 t=selected.StreamBodyTrace.__new__(selected.StreamBodyTrace);t.recorder=Recorder();t.stream=3;t.incidents=memory_sink();t.tail=tail;t.drops=0;return t

def test_exact_original_6690byte_second_fault_survives_active_incident_tail():
 faults=[r for r in original_fixture()['events']if r['event']['kind']=='body_fault'];assert len(faults)==2
 assert [len(json.dumps(r['event'],separators=(',',':')).encode())for r in faults]==[6688,6690]
 t=trace();assert t.record(producer_event(faults[0]['event']));t.tail=8
 assert t.record(producer_event(faults[1]['event']))
 assert t.drops==t.incidents.drops==0 and t.tail==7
 for row,(_,raw)in zip(faults,t.recorder.rows):assert pickle.loads(raw)==row['event']
 summary=t.incidents.pre[-1];original=faults[1]['event']
 assert summary['kind']=='body_fault_summary'and summary['original_kind']=='body_fault'and summary['original_stream']==3
 assert summary['reason']==original['reason']and summary['now_ns']==original['now_ns']and summary['context']==original['context']
 assert summary['physics_revision']==original['measured']['revision']and summary['observation_ns']==original['measured']['sample_ns']
 assert len(json.dumps(summary).encode())<=4096 and'measured'not in summary

def test_all_genuine_original_events_retain_exact_decoded_original_values():
 for row in original_fixture()['events']:
  t=trace(8);e=producer_event(row['event']);assert t.record(e)
  assert pickle.loads(t.recorder.rows[-1][1])==row['event']
  if row['event']['kind']=='guarded_motion_interval':
   saved=pickle.loads(t.recorder.rows[-1][1]);e['current_body'].position.flags.writeable=True;e['current_body'].position[0]+=1
   assert pickle.loads(t.recorder.rows[-1][1])==saved

@pytest.mark.parametrize('dtype',[np.float64,np.float32,np.int64,np.uint64,np.bool_])
def test_numeric_vector_conversion_preserves_scalar_types_and_exact_values(dtype):
 a=np.array([0,1,0,1],dtype=dtype);assert selected._body_event_value(a)==a.tolist()
 # Budget counts root array + converted list + each scalar, as before.
 budget=[len(a)+2];assert selected._body_event_value(a,budget=budget)==a.tolist()and budget==[0]
 with pytest.raises(ValueError):selected._body_event_value(a,budget=[len(a)+1])

@pytest.mark.parametrize('depth,size,accepted',[(30,2,True),(31,2,False),(31,0,True),(32,0,False)])
def test_vector_depth_boundary_is_not_weakened(depth,size,accepted):
 if accepted:assert selected._body_event_value(np.zeros(size),depth=depth)==[0.]*size
 else:
  with pytest.raises(ValueError):selected._body_event_value(np.zeros(size),depth=depth)

@pytest.mark.parametrize('array',[np.array([float('nan'),float('inf'),-float('inf')]),np.array([[1.,2.],[3.,4.]])])
def test_nonfinite_and_multidimensional_paths_keep_original_representation(array):
 value=selected._body_event_value(array)
 if array.ndim==1:assert value==[{'__teleop_evidence_float__':s}for s in('nan','inf','-inf')]
 else:assert value==array.tolist()
 assert sanitized(value)==value

@pytest.mark.parametrize('bad',[np.array(['x']),np.zeros(4097),np.array([object()]),{3:'invalid key'},{'x':'a'*4097}])
def test_original_numeric_key_string_and_structure_rejections_survive(bad):
 with pytest.raises(ValueError):sanitized(selected._body_event_value(bad))

def test_secret_filtering_and_exact_clock_integer_survive_fast_paths():
 t=trace();value=dict(kind='ordinary',source_ns=2**62+17,password='do-not-store',nested={'access_token':'do-not-store','text':'Bearer SECRET_token'},vector=np.array([1.,-0.]))
 assert t.record(value);saved=pickle.loads(t.recorder.rows[-1][1]);assert saved['source_ns']==2**62+17
 assert saved['password']==saved['nested']['access_token']=='[REDACTED]'and saved['nested']['text']=='Bearer [REDACTED]'
 assert b'do-not-store'not in t.recorder.rows[-1][1]and b'SECRET_token'not in t.recorder.rows[-1][1]

def test_original_offer_and_incident_losses_remain_independent_and_visible():
 e=next(r['event']for r in original_fixture()['events']if r['event']['kind']=='body_fault');t=trace(1);t.recorder.available=False
 assert not t.record(producer_event(e))and t.drops==1 and t.incidents.drops==0
 t=trace(1);t.incidents.normal.full=True
 assert not t.record(producer_event(e))and t.drops==1 and t.incidents.drops==1

def test_oversized_summary_is_reported_after_complete_original_retention():
 e=next(r['event']for r in original_fixture()['events']if r['event']['kind']=='body_fault');e=copy.deepcopy(e);e['context']=['x'*3000,'y'*3000];t=trace(1)
 assert not t.record(e)and t.drops==1 and len(t.recorder.rows)==1 and t.incidents.event_serial==0


def test_extended_numeric_and_array_subclasses_keep_checked_fallback():
 with pytest.raises(ValueError):selected._body_event_value(np.array([1.],dtype=np.longdouble))
 class Special(np.ndarray):
  def tolist(self):return {'password':'must-still-redact','payload':[1,2,3]}
 a=np.zeros(2).view(Special)
 assert sanitized(selected._body_event_value(a))=={'password':'[REDACTED]','payload':[1,2,3]}

def test_large_unsigned_integer_vector_is_bit_exact():
 a=np.array([2**63+17,2**64-1],dtype=np.uint64)
 assert sanitized(selected._body_event_value(a))==[2**63+17,2**64-1]

@pytest.mark.parametrize('length,accepted',[(4094,True),(4095,False)])
def test_original_4096node_body_conversion_limit(length,accepted):
 if accepted:assert selected._body_event_value(np.zeros(length))==[0.]*length
 else:
  with pytest.raises(ValueError):selected._body_event_value(np.zeros(length))

def test_foreign_dataclass_is_not_hidden_by_secret_redaction():
 from dataclasses import dataclass
 @dataclass
 class Foreign:value:int
 with pytest.raises(ValueError,match='owned_complete_body_dataclass_required'):
  sanitized(selected._body_event_value({'password':Foreign(1)}))

def test_two_real_faults_and_eight_original_intervals_seal_complete_durable_tails(tmp_path):
 import time
 class DurableRecorder(Recorder):
  def stream(self,*_):return 3
 r=DurableRecorder();t=selected.StreamBodyTrace(r,tmp_path/'incidents')
 data=original_fixture();faults=[v['event']for v in data['events']if v['event']['kind']=='body_fault'];triggers=[v['event']for v in data['events']if v['event']['kind']=='fault-trigger'];intervals=[v['event']for v in data['events']if v['event']['kind']=='guarded_motion_interval'][:8];assert len(intervals)==8
 try:
  deadline=time.monotonic()+3
  while t.incidents.health.value==0 and time.monotonic()<deadline:time.sleep(.005)
  assert t.incidents.health.value==1
  for event,trigger in zip(faults,triggers):
   assert t.record(producer_event(event))
   assert t.fault(trigger['reason'],trigger['event'],epoch=trigger['epoch'],material_identity=trigger['material_identity'])
  for interval in intervals:assert t.record(producer_event(interval))
 finally:receipt=t.close()
 assert receipt['incidents']['capture_complete']and receipt['stream_drops']==0
 tasks=list((tmp_path/'incidents/analysis-queue').glob('*.json'));assert len(tasks)==2
 for p in tasks:
  task=json.loads(p.read_text());tail=json.loads((tmp_path/'incidents'/task['tail_evidence']).read_text())
  assert tail['complete']and tail['missing_events']==0 and len(tail['post'])==8
  assert all(len(json.dumps(e,separators=(',',':')).encode())<=4096 for e in tail['post'])
  ids=[e['original_interval_id']for e in tail['post']if e['kind']=='guarded_motion_interval_summary']
  assert ids==[e['interval_id']for e in intervals[:len(ids)]]
 assert [pickle.loads(raw)for _,raw in r.rows if pickle.loads(raw).get('kind')=='body_fault']==faults
