"""Passive production seams and strict prospective mixed-original classification."""
from pathlib import Path
from types import SimpleNamespace
import ast,base64,copy,hashlib,importlib.util,json,os,queue,sys,threading,time
import pytest
H=Path(__file__).resolve().parents[2]
DEFAULT_EVIDENCE=H/'output/course-loss-v15'
if not DEFAULT_EVIDENCE.is_dir():DEFAULT_EVIDENCE=H.parent/'qualification/evidence/outward-swivel-20261026'
O=Path(os.environ.get('TELEOP_FEEDBACK_TRACE_EVIDENCE',DEFAULT_EVIDENCE))
sys.path.insert(0,str(H/'candidate/tools'))
spec=importlib.util.spec_from_file_location('feedback_reader_v2',O/'feedback_stage_reader_v2.py');reader=importlib.util.module_from_spec(spec);spec.loader.exec_module(reader)
legacy_spec=importlib.util.spec_from_file_location('old_reader_v1',O/'frozen-v2/analyze_owned_control_trace.py');legacy=importlib.util.module_from_spec(legacy_spec);legacy_spec.loader.exec_module(legacy)
from test_owned_control import setup
from test_operator_link import valid_feedback
from teleop_v2.operator_link import FEEDBACK,pack,OperatorEndpoint
from operator_gateway import OperatorGateway

def original():
 value=valid_feedback();raw=pack(value);now=100
 row=dict(kind='feedback_stage',schema='feedback-stage-v1',stage='owner_offer',started_ns=now,finished_ns=now+1,packet_sha256=hashlib.sha256(raw).hexdigest(),bytes=len(raw),raw_hex=raw.hex(),original_ns=value['original_ns'],observation_sequence=value['observation_sequence'],lifecycle_observed_ns=value.get('lifecycle',{}).get('observed_ns'),offered=True)
 native=dict(sender='local_feedback',dequeued_ns=102,local_entry_ns=102,post_parse_ns=103,delivery_started_ns=104,finished_ns=105,packet_sha256=row['packet_sha256'],bytes=len(raw),items=1,success=True)
 cache={k:v for k,v in row.items()if k not in ('raw_hex','offered')};cache.update(stage='gateway_cache',started_ns=104,finished_ns=107,request_id=None,observation_index=1)
 selected={**cache,'stage':'stream_select','started_ns':108,'finished_ns':109,'request_id':1,'observation_index':2}
 return row,native,cache,selected

def test_real_native_records_original_hash_and_slot_write_without_changing_delivery():
 r,i,c,n,e,t=setup();value=valid_feedback();value['robot_id']='sim';value['stamp']['session_epoch']=r.s.session_epoch;raw=pack(value)
 assert i.local_executor(raw,FEEDBACK)and c['view_feedback'].get_nowait()==raw
 row=dict(zip(['sender','dequeued_ns','delivery_started_ns','finished_ns','queued_after_dequeue','bytes','preceding_empty_polls','success','items','packet_sha256','local_entry_ns','post_parse_ns'],t.rows[-1],strict=True))
 assert row['sender']=='local_feedback'and row['packet_sha256']==hashlib.sha256(raw).hexdigest()
 assert reader.classify_native([row],legacy.join)==([], [row])
 def broken(*a,**k):raise RuntimeError('diagnostic only')
 t.record=broken
 assert i.local_executor(raw,FEEDBACK)and c['view_feedback'].get_nowait()==raw
 assert n['feedback_trace_failures']==1 and t.dropped==1 and not e

def test_real_gateway_sole_reader_and_selected_hash_use_existing_observer():
 rows=[];endpoint=OperatorEndpoint(queue.Queue(),queue.Queue(),queue.Queue(),lambda raw:True,lambda raw:True,queue.Queue())
 gateway=OperatorGateway(dict(bootstrap={},endpoint=endpoint),feedback_observer=rows.append)
 stop=threading.Event();thread=threading.Thread(target=gateway.run,args=(stop,));thread.start();raw=pack(valid_feedback())
 try:
  endpoint.feedback_in.put_nowait(raw)
  end=time.monotonic()+1
  while gateway.latest_feedback is None and time.monotonic()<end:time.sleep(.001)
  assert gateway.feedback_snapshot(7)==base64.b64encode(raw).decode()
  assert [r['stage']for r in rows]==['gateway_cache','stream_select']
  assert all(r['packet_sha256']==hashlib.sha256(raw).hexdigest()for r in rows)
  assert rows[-1]['request_id']==7
  gateway.feedback_observer=lambda row:(_ for _ in ()).throw(RuntimeError('observer'))
  assert gateway.feedback_snapshot(8)==base64.b64encode(raw).decode()
  assert gateway.failure is None and gateway.counts['feedback_trace_failures']==1
  with pytest.raises(ValueError,match='observer failure'):
   reader.check_observer_accounting(dict(cycles=1,action_history=dict(drops=0),view=dict(control=dict(counts=gateway.counts))),1,1)
 finally:stop.set();thread.join(1);assert not thread.is_alive()

def test_real_owner_feedback_observer_failure_does_not_change_health():
 from test_candidate_runtime import rig
 from browser_actions import BrowserActions
 r,_=rig();packets=[]
 owner=BrowserActions(r,SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='profile')),transport=SimpleNamespace(offer_operator_feedback=lambda raw:packets.append(raw)or True)))
 owner.feedback();row=owner.rows[-1]
 assert row['stage']=='owner_offer'and bytes.fromhex(row['raw_hex'])==packets[-1]
 assert reader.packet(row)==hashlib.sha256(packets[-1]).hexdigest()
 class Broken:
  def append(self,row):raise RuntimeError('observer')
 owner.rows=Broken();was=r.supervisor.healthy;owner.feedback()
 assert len(packets)==2 and r.supervisor.healthy is was and not owner.closed
 assert owner.counts['feedback_trace_failures']==1

def test_strict_mixed_reader_keeps_all_rows_and_completed_video_equals_served():
 owner,native,cache,selection=original()
 video=dict(started_ns=1,finished_ns=2,packet_sha256='b'*64,reference=dict(epoch='e',frame_id=1,profile_hash='p'),original_ns='1',bytes=20,completed=True,observation_index=3)
 feedback,counts=reader.classify_deliveries([cache,selection,video],dict(delivery_records=3,delivery_evidence_dropped=0,served=1))
 assert counts==dict(records=3,video=1,feedback=2,completed_video=1)
 result=reader.join_feedback([owner],[native],feedback)
 assert result['all_rows_classified']and not result['owner_not_observed_native']and not result['native_not_observed_cache']
 reader.check_observer_accounting(dict(cycles=1,action_history=dict(drops=0),view=dict(control=dict(counts=dict(feedback=1)))),1,1)
 # Latest replacement is explicit evidence, never silently filtered.
 result=reader.join_feedback([owner],[],[]);assert result['owner_not_observed_native']==[owner['packet_sha256']]

@pytest.mark.parametrize('mutation',['unknown_native','unknown_stage','unknown_delivery','hash','size','time','owner_identity','unmatched','index','video_count','unmatched_control','owner_drops','observer_failure','owner_omission','cache_omission'])
def test_reader_rejects_corruption_unknown_stages_and_incomplete_control(mutation):
 owner,native,cache,selection=original()
 with pytest.raises((ValueError,AssertionError)):
  if mutation=='unknown_native':reader.classify_native([{**native,'sender':'mystery'}],legacy.join)
  elif mutation=='unknown_stage':reader.packet({**owner,'stage':'mystery'})
  elif mutation=='unknown_delivery':reader.classify_deliveries([{**cache,'kind':'mystery'}],dict(delivery_records=1,delivery_evidence_dropped=0,served=0))
  elif mutation=='hash':reader.packet({**owner,'packet_sha256':'a'*64})
  elif mutation=='size':reader.packet({**owner,'bytes':1201})
  elif mutation=='time':reader.packet({**owner,'finished_ns':99})
  elif mutation=='owner_identity':reader.packet({**owner,'original_ns':owner['original_ns']+1})
  elif mutation=='unmatched':reader.join_feedback([], [native],[])
  elif mutation=='index':reader.classify_deliveries([{**cache,'observation_index':2}],dict(delivery_records=1,delivery_evidence_dropped=0,served=0))
  elif mutation=='video_count':reader.classify_deliveries([cache],dict(delivery_records=1,delivery_evidence_dropped=0,served=1))
  elif mutation in {'owner_drops','observer_failure','owner_omission','cache_omission'}:
   preview=dict(cycles=1,action_history=dict(drops=int(mutation=='owner_drops')),view=dict(control=dict(counts=dict(feedback=1,feedback_trace_failures=int(mutation=='observer_failure')))))
   reader.check_observer_accounting(preview,int(mutation!='owner_omission'),int(mutation!='cache_omission'))
  else:reader.classify_native([{**native,'sender':'local_receive_acks'}],legacy.join)

def test_frozen_complete_control_join_is_unchanged_when_feedback_is_classified():
 _,native,_,_=original();send=dict(sender='local_send_acks',dequeued_ns=1,delivery_started_ns=2,finished_ns=6,bytes=10,items=1,success=True,packet_sha256='c'*64)
 received=dict(sender='local_receive_acks',local_entry_ns=3,post_parse_ns=4,bytes=10,items=1,success=True,packet_sha256='c'*64)
 assert reader.classify_native([send,native,received],legacy.join)==(legacy.join([send,received]),[native])

def test_existing_stream_and_view_wiring_use_feedback_snapshot_and_existing_observer():
 text=(H/'candidate/tools/operator_control_stream.py').read_text();assert 'latest=gateway.feedback_snapshot(sequence)'in text
 text=(H/'candidate/tools/operator_view.py').read_text();assert 'gateway.feedback_observer=observe_delivery'in text

def test_feedback_archive_failure_only_marks_incomplete_and_cannot_stop_view_or_control():
 tree=ast.parse((H/'candidate/tools/operator_view.py').read_text());outer=next(n for n in tree.body if isinstance(n,ast.FunctionDef)and n.name=='_view_loop')
 function=next(n for n in outer.body if isinstance(n,ast.FunctionDef)and n.name=='archive_deliveries')
 q=queue.Queue();q.put(json.dumps({'kind':'feedback_stage'}).encode());ending=threading.Event();ending.set();stop=threading.Event();ready=threading.Event();ready.set()
 class Broken:
  def offer(self,raw):raise RuntimeError('feedback journal failure')
  def note_failure(self):raise RuntimeError('diagnostic status failure')
 state={'delivery_evidence_dropped':0,'failure':None}
 ns=dict(delivery_stop=ending,delivery_queue=q,Empty=queue.Empty,journals={'deliveries':Broken()},delivery_lock=threading.Lock(),state=state,json=json,ready=ready,stop=stop)
 exec(compile(ast.Module(body=[function],type_ignores=[]),'exact_archive_deliveries','exec'),ns);ns['archive_deliveries']()
 assert state['delivery_evidence_dropped']==1 and state['failure']is None and not stop.is_set()and ready.is_set()
