"""Actual passive callback/ring sources plus unknown/stale/failure eviction gates."""
from pathlib import Path
import os,sys
sys.path.append(str(Path(os.environ.get("TELEOP_MINIMAL_TEST_CANDIDATE",Path(__file__).resolve().parents[1]/"candidate"))/"tools"))
from types import SimpleNamespace
import json,queue,time
import pytest
from teleop_v2.rolling_evidence import COUNTER_KEYS,atomic,chunks
from teleop_v2.journal_archive import JournalArchive
from teleop_v2.journal_retention import StreamedJournal
from teleop_v2.operator_link import OperatorEndpoint,pack
from operator_gateway import OperatorGateway
from owner_heap import FrozenHistory
from records import observer_snapshot
from rolling_g4 import OnlineCampaign

def counters_reader(tmp_path):
 r=object.__new__(OnlineCampaign);r.root=tmp_path;r.observer_counters={k:None for k in COUNTER_KEYS};r.observer_counters['validator_failures']=0
 r.counter_times={k:None for k in ('owner','journal','browser')};r.counter_started_ns=time.monotonic_ns();r.counter_ready=False
 r.gateway_stream=None;r.gateway_owner=None;r.gateway_journal=None
 return r

def test_actual_gateway_observer_failure_reaches_existing_shared_ring_and_owner_snapshot(tmp_path):
 root=tmp_path/'rolling';root.mkdir();atomic(root/'validator.json',dict(original_ns=time.monotonic_ns()))
 archive=JournalArchive(tmp_path/'journal',quota_bytes=2**20,segment_bytes=128,min_free_bytes=0,compression='xz',rolling_root=root)
 journal=StreamedJournal(archive,'operator-view:deliveries',2048)
 history=FrozenHistory(max_records=8,max_record_bytes=1024,max_total_bytes=4096)
 actions=SimpleNamespace(rows=history,counts={});records=SimpleNamespace(event_drops=0);recorder=SimpleNamespace(ring=SimpleNamespace(dropped=0))
 view=SimpleNamespace(journals=dict(deliveries=journal),ready=SimpleNamespace(is_set=lambda:True),process=SimpleNamespace(exitcode=None))
 endpoint=OperatorEndpoint(queue.Queue(),queue.Queue(),queue.Queue(),lambda raw:True,lambda raw:True,queue.Queue())
 gateway=OperatorGateway(dict(bootstrap={},endpoint=endpoint),feedback_observer=lambda row:(_ for _ in ()).throw(RuntimeError('injected passive observer loss')),feedback_failure_observer=journal.note_feedback_failure)
 try:
  for i in range(8):assert journal.append(dict(original_ns=i,payload='original'*12))
  deadline=time.monotonic()+2
  while not list(chunks(root,'journal')) and time.monotonic()<deadline:time.sleep(.001)
  rows=list(chunks(root,'journal'));assert rows
  assert rows[0]['producer_counters'][str(journal.stream)]==dict(dropped=0,health_fault=0,feedback_trace_failures=0)
  online=counters_reader(root);online.observe_journal_counters(rows[0]);online.observe_owner_counters(observer_snapshot(actions,view,records,recorder))
  assert online.observer_counters['gateway_feedback_trace_failures']==0
  value=dict(schema='operator-feedback-v1',robot_id='robot',participant_id='operator',stamp=dict(session_epoch='session',grab_generation=0,stop_generation=2,config_hash='config',model_hash='model',scene_revision=0,calibration_revision=1),grab_generations=[3,4],clock_epoch='robot-clock',original_ns=123,label='Stopped',observation_sequence=7,stationary=[True,True])
  gateway.latest_feedback=__import__('base64').b64encode(pack(value)).decode()
  assert gateway.feedback_snapshot(7)==gateway.latest_feedback and gateway.failure is None
  assert gateway.counts['feedback_trace_failures']==1 and journal.ring.load(184)==1 and journal.ring.load(80)==1
  original=observer_snapshot(actions,view,records,recorder)
  assert original['gateway_feedback_trace_failures']==1
  with pytest.raises(ValueError,match='gateway_observer_loss'):online.observe_owner_counters(original)
  assert online.observer_counters['gateway_feedback_trace_failures']==1
  assert all((archive.root/r['name']).exists() for r in rows)
 finally:archive.close()

def test_actual_owner_history_rejection_is_observed_without_fabricated_zero(tmp_path):
 history=FrozenHistory(max_records=2,max_record_bytes=128,max_total_bytes=256)
 assert not history.append('large-original'*100)
 actions=SimpleNamespace(rows=history,counts={});view=SimpleNamespace(journals=None)
 row=observer_snapshot(actions,view,SimpleNamespace(event_drops=0),SimpleNamespace(ring=SimpleNamespace(dropped=0)))
 assert row['owner_history_drops']==1 and row['gateway_feedback_trace_failures'] is None
 online=counters_reader(tmp_path);online.observe_owner_counters(row)
 with pytest.raises(ValueError,match='original_observer_loss'):online.counters_available()

def test_unknown_counter_startup_uses20s_then_fails_boundedly(tmp_path):
 online=counters_reader(tmp_path);online.counter_started_ns=time.monotonic_ns()-13_500_000_000
 assert online.counters_available() is False
 online.counter_started_ns=time.monotonic_ns()-20_100_000_000
 with pytest.raises(ValueError,match='unavailable_after_startup'):online.counters_available()

def test_stale_live_counter_blocks_progress_but_clean_closed_source_keeps_original_frontier(tmp_path):
 online=counters_reader(tmp_path);online.observer_counters={k:0 for k in COUNTER_KEYS};now=time.monotonic_ns()
 online.counter_times=dict(owner=now,journal=now,browser=now-11_000_000_000)
 with pytest.raises(ValueError,match='stale_original_observer_counters:browser'):online.counters_available()
 (tmp_path/'browser').mkdir();atomic(tmp_path/'browser/state.json',dict(closed=True,error=None))
 assert online.counters_available() is True and online.counter_times['browser']==now-11_000_000_000


def test_finalization_marker_requires_resource_eof_and_owned_launcher_exit(tmp_path):
 import gzip
 from g4_runner import publish_closed_inputs
 from rolling_g4 import verify_closed_inputs
 root=tmp_path/'rolling-evidence';root.mkdir();(tmp_path/'runtime').mkdir();(tmp_path/'browser').mkdir()
 (tmp_path/'runtime/preview-result.json').write_text('{}')
 (tmp_path/'browser/browser-result.json').write_text('{}')
 stream=gzip.open(tmp_path/'resources.jsonl.gz','wt');stream.write('{"original":1}\n')
 try:
  for closed,exited in ((False,True),(True,False)):
   with pytest.raises(ValueError,match='inputs_not_closed'):publish_closed_inputs(tmp_path,resources_closed=closed,owner_exited=exited)
  assert not (root/'inputs-closed.json').exists()
 finally:stream.close()
 marker=publish_closed_inputs(tmp_path,resources_closed=stream.closed,owner_exited=True)
 assert verify_closed_inputs(tmp_path)==marker
 with gzip.open(tmp_path/'resources.jsonl.gz','rt') as source:assert json.loads(next(source))=={'original':1}
 (tmp_path/'runtime/preview-result.json').write_text('{"changed":1}')
 with pytest.raises(ValueError,match='closed_original_input_changed'):verify_closed_inputs(tmp_path)


def test_known_final_failure_freezes_before_any_checkpoint_or_eviction(tmp_path):
 online=object.__new__(OnlineCampaign);online.root=tmp_path
 called=[]
 def forbidden_checkpoint():
  called.append(True)
  raise RuntimeError('checkpoint_called_after_known_failure')
 online.checkpoint=forbidden_checkpoint
 with pytest.raises(ValueError,match='final_original_checks_failed'):online.seal(False)
 assert called==[]
 assert json.loads((tmp_path/'failure.json').read_text())['reason']=='final_original_checks_failed'


def test_failure_context_preserves_numpy_original_checks_and_unknown_counters(tmp_path):
 import numpy as np
 online=counters_reader(tmp_path)
 online.reader=SimpleNamespace(record_serial=7,browser=SimpleNamespace(row_count=3,checks={'coherent':np.bool_(False)}),owner_checks={'clear':np.bool_(True)},window_reports=[{'index':np.int64(1),'checks':{'complete':np.bool_(False)}}])
 online.join=SimpleNamespace(binding={'reader_sha256':'original-reader'})
 online.journal=SimpleNamespace(records=5);online.dirs={'owner':tmp_path/'originals'}
 online.failure_context(ValueError('original_collision_join_failed'))
 context=json.loads((tmp_path/'failure-context.json').read_text())
 assert context['reason']=='ValueError:original_collision_join_failed'
 assert context['owner_checks']=={'clear':True}
 assert context['browser_checks']=={'coherent':False}
 assert context['windows']==[{'index':1,'checks':{'complete':False}}]
 assert context['observer_counters']['gateway_feedback_trace_failures'] is None
 assert context['observer_counters']['validator_failures']==1
