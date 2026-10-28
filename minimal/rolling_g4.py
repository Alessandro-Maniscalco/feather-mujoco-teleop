"""Live storage adapter for the existing independent G4 numerical reader."""
from pathlib import Path
import base64,gzip,hashlib,json,pickle,time
from teleop_v2.rolling_evidence import JoinedEvidence,chunks,checked_path,load,freeze,sha,atomic,COUNTER_KEYS
from teleop_v2.stream_recording import read_closed_chunk
from teleop_v2.journal_archive import ClosedJournalReader

class SparseOriginals:
 def __init__(self):self.edges={};self.clock_epoch=None
 def action(self,row):
  if row.get('kind')=='clock_proof':
   epoch=row.get('proof',{}).get('clock_epoch')
   if epoch!=self.clock_epoch:self.clock_epoch=epoch;return True
   return False
  if row.get('kind')!='action':return False
  action=json.loads(bytes.fromhex(row['raw_hex']));kind=action['action_type']
  if kind in ('presentation','head','body'):return False
  if kind in ('stop','calibrate','begin_grab'):return True
  if kind not in ('tracking','focus','grip','release','b','y','neutral'):return False
  key=(kind,action['channel']);payload=action.get('payload',{})
  value=(payload.get('pressed'),payload.get('edge_generation'),action.get('session_epoch'),action.get('stop_generation'),action.get('calibration_revision'))
  if kind=='neutral' and key in self.edges:return False
  if self.edges.get(key)==value:return False
  self.edges[key]=value;return True
 def event(self,row):
  if row.get('kind') in ('minimal_fault','rolling_observer_counters'):return True
  return row.get('kind')=='minimal_runtime_event' and row.get('event',{}).get('kind') in (
   'operation','collision_hold','collision_recovery_enter','collision_recovery_end','park_rejected','ik_worker_recovery')


def critical_browser(sample,actions,sequence):
 if not (sample.get('markers') or sample.get('grant_bindings') or sample.get('selected_event_action_ids')):return None
 critical=dict(stream='browser',sequence=sequence,original_ns=sample['original_ns'],markers=sample.get('markers',[]),
  grant_bindings=sample.get('grant_bindings',[]),clock_proof=sample.get('clock_proof'),selected_actions=[])
 for aid in dict.fromkeys([*sample.get('selected_event_action_ids',[]),*(b['action_id'] for b in sample.get('grant_bindings',[]))]):
  found=actions.accepted[aid]
  critical['selected_actions'].append(dict(action_id=aid,action_b64=base64.b64encode(found['action_raw']).decode(),ack_b64=base64.b64encode(found['ack_raw']).decode(),received_ns=found['received_ns'],client_admitted=found['client_admitted']))
 return critical


def verify_closed_inputs(output):
 output=Path(output);marker=load(output/'rolling-evidence/inputs-closed.json')
 names=('resources.jsonl.gz','runtime/preview-result.json','browser/browser-result.json')
 if marker.get('schema')!='rolling-inputs-closed-v1' or set(marker.get('files',{}))!=set(names):raise ValueError('original_inputs_closed_marker')
 for name in names:
  row=marker['files'][name];p=output/name
  if type(row.get('bytes'))is not int or p.stat().st_size!=row['bytes'] or sha(p)!=row.get('sha256'):raise ValueError('closed_original_input_changed:'+name)
 return marker


class OnlineCampaign:
 def __init__(self,reader,diagnostic=False):
  if reader.retention.get('retention_mode')!='rolling60':raise ValueError('explicit_rolling_profile_required')
  self.reader=reader;self.diagnostic=diagnostic;reader.diagnostic_seconds=90 if diagnostic else None;reader.online=self;reader.action_evidence.recent_state_limit=64
  self.root=reader.runtime.parent/'rolling-evidence'
  directories=dict(owner=reader.runtime/'originals',journal=reader.runtime/'journal-archive',browser=reader.browser_dir)
  binding=dict(diagnostic_seconds=90 if diagnostic else None,course_sha256=sha(reader.course_path),retention_sha256=sha(reader.retention_path),configuration_identity=reader.cfg.identity,model_identity=reader.plant.model.identity,timing_limits=reader.timing_limits,
   reader_sha256=sha(Path(__file__).parent/'read_g4_campaign.py'),adapter_sha256=sha(__file__),
   source_inventory_sha256=sha(reader.runtime.parent/'source-before.json'),runtime_identity_sha256=sha(reader.runtime.parent/'runtime-identity-before.json'))
  self.join=JoinedEvidence(self.root,directories,binding);self.dirs=directories
  self.owner_index=self.browser_index=self.journal_index=0;self.browser_raw_bytes=self.browser_bytes=0
  self.owner_validated_records=0;self.owner_pending=[];self.journal=ClosedJournalReader();self.critical=[];self.window_count=0;self.sparse=SparseOriginals();self.observer_counters={k:None for k in COUNTER_KEYS};self.observer_counters['validator_failures']=0;self.counter_times={k:None for k in ('owner','journal','browser')};self.counter_started_ns=time.monotonic_ns();self.counter_ready=False;self.gateway_stream=None;self.gateway_owner=None;self.gateway_journal=None
  self.monotone_owner={k for k,v in reader.owner_checks.items() if v is True}
  self.monotone_browser={k for k,v in reader.browser.checks.items() if v is True}
  original=reader._process_record
  def process(serial,stream,raw,decoded=None):
   original(serial,stream,raw,decoded)
   if stream==0:self.critical.append(dict(stream='owner',sequence=serial,payload_b64=base64.b64encode(raw).decode()))
   elif stream==reader.action_stream_id:
    row=decoded if decoded is not None else pickle.loads(raw)
    if self.sparse.action(row):self.critical.append(dict(stream='owner',sequence=serial,payload_b64=base64.b64encode(raw).decode()))
   elif stream==reader.event_stream_id:
    row=decoded if decoded is not None else pickle.loads(raw)
    if row.get('kind')=='rolling_observer_counters':self.observe_owner_counters(row)
    if self.sparse.event(row):self.critical.append(dict(stream='owner',sequence=serial,payload_b64=base64.b64encode(raw).decode()))
   self.check_negative()
  reader._process_record=process
 def observe_owner_counters(self,row):
  keys=('owner_history_drops','owner_feedback_trace_failures','owner_event_drops','owner_record_drops')
  for key in keys:
   value=row.get(key)
   if type(value)is not int or value<0:raise ValueError('unknown_or_malformed_owner_observer_counter:'+key)
   self.observer_counters[key]=value
  gateway=row.get('gateway_feedback_trace_failures')
  if gateway is not None:
   if type(gateway)is not int or gateway<0 or type(row.get('gateway_source_stream'))is not int:raise ValueError('malformed_gateway_counter_binding')
   self.gateway_owner=gateway;self.gateway_stream=row['gateway_source_stream']
  stamp=row.get('original_ns')
  if type(stamp)is not int or stamp<0:raise ValueError('malformed_owner_counter_time')
  self.counter_times['owner']=stamp;self.merge_gateway_counter()
 def merge_gateway_counter(self):
  values=[x for x in (self.gateway_owner,self.gateway_journal) if x is not None]
  if any(x!=0 for x in values):
   self.observer_counters['gateway_feedback_trace_failures']=max(values);raise ValueError('original_gateway_observer_loss')
  if len(values)==2:self.observer_counters['gateway_feedback_trace_failures']=max(values)
 def observe_journal_counters(self,row):
  counters=row.get('producer_counters');stamp=row.get('counter_observed_ns')
  if type(counters)is not dict or set(counters)!=set(row['streams']) or type(stamp)is not int:raise ValueError('missing_original_journal_counter_evidence')
  for values in counters.values():
   if type(values)is not dict or set(values)!={'dropped','health_fault','feedback_trace_failures'} or any(type(x)is not int or x<0 for x in values.values()):raise ValueError('malformed_original_journal_counters')
  self.observer_counters['journal_record_drops']=sum(v['dropped'] for v in counters.values())
  self.observer_counters['journal_source_health_faults']=sum(v['health_fault'] for v in counters.values())
  gateway=[int(k) for k,label in row['streams'].items() if label=='operator-view:deliveries']
  if len(gateway)==1:
   if self.gateway_stream is not None and self.gateway_stream!=gateway[0]:raise ValueError('gateway_counter_stream_identity')
   self.gateway_journal=counters[str(gateway[0])]['feedback_trace_failures']
  self.counter_times['journal']=stamp;self.merge_gateway_counter()
 def observe_browser_counters(self,row):
  values=[row.get(name,{}).get('dropped') for name in ('frameHistory','frameRequests','clocks','session_events')]
  values.extend((row.get('sessions',{}).get('eventsDropped'),row.get('http',{}).get('counts',{}).get('historyDropped')))
  if any(type(x)is not int or x<0 for x in values):raise ValueError('missing_original_browser_loss_counters')
  self.observer_counters['browser_history_drops']=sum(values)
  self.observer_counters['browser_drain_failures']=int(self.reader.browser.checks['browser_drain_sequences_complete'] is not True)
  if self.reader.browser.latest_proof:
   cp,observed=self.reader.browser.latest_proof
   marker=dict(original_ns=int(row['original_ns']),clock_proof=dict(epoch=cp.clock_epoch,lower=cp.offset_lower_ns,upper=cp.offset_upper_ns,established=cp.established_ns,expires=cp.expires_ns,drift=cp.drift_ppm))
   self.counter_times['browser']=self.reader.normal.inverse_marker(marker,observed_ns=observed)[0]
 def counters_available(self):
  now=time.monotonic_ns()
  if any(v is not None and (type(v)is not int or v!=0) for v in self.observer_counters.values()):raise ValueError('original_observer_loss')
  known=all(type(v)is int for v in self.observer_counters.values()) and all(type(v)is int for v in self.counter_times.values())
  if not known:
   if now-self.counter_started_ns>20_000_000_000:raise ValueError('live_observer_counters_unavailable_after_startup')
   return False
  self.counter_ready=True
  for stream,stamp in self.counter_times.items():
   state=self.root/stream/'state.json';closed=state.exists() and load(state).get('closed') is True
   if not closed and now-stamp>10_000_000_000:raise ValueError('stale_original_observer_counters:'+stream)
  return True
 def check_negative(self):
  if any(v is not None and (type(v)is not int or v!=0) for v in self.observer_counters.values()):raise ValueError('original_observer_loss')
  r=self.reader
  failed=[k for k in self.monotone_owner if r.owner_checks[k] is not True]+[k for k in self.monotone_browser if r.browser.checks[k] is not True]
  if failed:raise ValueError('online_original_check_failed:'+','.join(sorted(failed)))
 def poll(self):
  self.join.heartbeat();now=time.monotonic_ns()
  for stream in ('owner','journal','browser'):
   state=self.root/stream/'state.json'
   if state.exists():
    row=load(state)
    if row.get('error'):raise ValueError('rolling_producer_failure:'+stream+':'+str(row['error']))
    if row.get('closed') is not True and now-row['original_ns']>10_000_000_000:raise ValueError('rolling_observer_stalled:'+stream)
  self.journals();self.counters_available()
 def journals(self):
  for row in chunks(self.root,'journal',self.journal_index):
   self.journal.consume(self.dirs['journal'],row);self.observe_journal_counters(row);self.join.accept('journal',row);self.journal_index+=1
 def owners(self):
  while True:
   row=next(chunks(self.root,'owner',self.owner_index),None)
   if row is None:
    state=self.root/'owner/state.json'
    if state.exists() and load(state).get('closed') is True:return
    self.poll();time.sleep(.02);continue
   for record in read_closed_chunk(self.dirs['owner'],row):yield record
   self.owner_pending.append(row);self.owner_index+=1
 def checkpoint(self):
  r=self.reader;self.poll();self.check_negative()
  while self.owner_pending and self.owner_pending[0]['last_sequence']<=r.record_serial:
   row=self.owner_pending.pop(0);self.join.accept('owner',row);self.owner_validated_records+=row['records']
  if not self.counters_available():return
  reports=r.window_reports[self.window_count:]
  quality_ns=None
  if r.window_reports and r.browser.latest_proof:
   cp,observed=r.browser.latest_proof
   boundary=r.origin_ns+(r.window_reports[-1]['index']+1)*30_000_000_000
   marker=dict(original_ns=boundary,clock_proof=dict(epoch=cp.clock_epoch,lower=cp.offset_lower_ns,upper=cp.offset_upper_ns,established=cp.established_ns,expires=cp.expires_ns,drift=cp.drift_ppm))
   quality_ns=r.normal.inverse_marker(marker,observed_ns=observed)[0]
   if self.join.quality_ns is not None:quality_ns=max(quality_ns,self.join.quality_ns)
  committed=self.join.checkpoint(dict(owner=self.owner_validated_records,journal=self.journal.records,browser=r.browser.row_count),reports,self.critical,quality_ns=quality_ns,observer_counters=self.observer_counters,counter_frontier_ns=min(self.counter_times.values()))
  if committed:self.critical=[];self.window_count=len(r.window_reports)
 def finish_journals(self,close):
  self.journals();manifest=load(self.dirs['journal']/'manifest.json');result=self.journal.finish(manifest)
  state=load(self.root/'journal/state.json')
  if state.get('closed') is not True or state.get('error') is not None or state.get('chunks')!=self.journal_index:raise ValueError('incomplete_rolling_journal_close')
  committed=list(chunks(self.root,'journal'))
  if len(committed)!=self.journal_index or len(manifest['segments'])!=self.journal_index or manifest['bytes']!=sum(v['bytes'] for v in committed):raise ValueError('rolling_journal_manifest_inventory')
  for expected,actual in zip(committed,manifest['segments']):
   if any(expected[k]!=actual[k] for k in actual):raise ValueError('rolling_journal_manifest_binding')
  terminal=close['journals']
  if terminal.get('state')!=4 or terminal.get('forced') is not False or terminal.get('exit_code')!=0 or terminal.get('error') is not None or terminal.get('manifest_sha256')!=sha(self.dirs['journal']/'manifest.json'):raise ValueError('incomplete_original_journal_process_close')
  terminal_counters=close['rolling_observer_terminal']
  for key in ('owner_history_drops','owner_feedback_trace_failures','owner_event_drops','owner_record_drops','gateway_feedback_trace_failures'):
   if type(terminal_counters.get(key))is not int or terminal_counters[key]!=0:raise ValueError('original_terminal_observer_loss')
   self.observer_counters[key]=terminal_counters[key]
  if close['action_history']['drops']!=self.observer_counters['owner_history_drops']:raise ValueError('owner_terminal_observer_counter_binding')
  self.observer_counters['gateway_feedback_trace_failures']=close['view']['control']['counts'].get('feedback_trace_failures',0)
  self.observer_counters['owner_record_drops']=load(self.dirs['owner']/'producer-result.json')['dropped']
  self.observer_counters['journal_record_drops']=sum(v['source_journal_dropped'] for v in manifest['streams'].values())
  self.observer_counters['journal_source_health_faults']=sum(v['source_health_fault'] for v in manifest['streams'].values())
  if any(type(v)is not int or v!=0 for v in self.observer_counters.values()):raise ValueError('original_observer_loss')
  receipt=close['route']['transport']['control_publish_journal'];k=int(receipt['stream']);ledger=manifest['streams'][str(k)]
  c=receipt.get('counters',{})
  if (c.get('state')!=4 or c.get('dropped')!=0 or c.get('committed')!=receipt.get('records') or c.get('durably_archived')!=receipt.get('records')):raise ValueError('incomplete_original_journal_terminal_counters')
  if terminal.get('bytes')!=manifest.get('bytes'):raise ValueError('original_journal_terminal_bytes')
  if receipt.get('complete') is not True or receipt['records']!=self.journal.counts[k] or receipt['bytes']!=self.journal.rawbytes[k] or receipt['sha256']!=self.journal.hashes[k].hexdigest():raise ValueError('original_control_terminal_binding')
  result.update(segment_names=[row['name'] for row in chunks(self.root,'journal')],original_files_sha256={})
  return result
 def failure_context(self,error):
  r=self.reader
  context=dict(schema='rolling-validation-failure-context-v1',reason=type(error).__name__+':'+str(error),
   original_ns=time.monotonic_ns(),binding=self.join.binding,counts=dict(owner=r.record_serial,journal=self.journal.records,browser=r.browser.row_count),
   counter_observed_ns=self.counter_times,observer_counters=dict(self.observer_counters,validator_failures=1),owner_checks=r.owner_checks,browser_checks=r.browser.checks,windows=r.window_reports[-2:],
   original_per_arm_grab_onsets=getattr(r,"motion_onsets",None),grab_onset_transition=getattr(r,"grab_onset_transition",None),
   latest_committed_checkpoint=load(self.root/'checkpoint.json') if (self.root/'checkpoint.json').exists() else None,
   retained_raw_directories={k:str(v) for k,v in self.dirs.items()})
  from records import plain
  atomic(self.root/'failure-context.json',plain(context))
 def seal(self,passed):
  if not passed:
   freeze(self.root,'final_original_checks_failed')
   raise ValueError('final_original_checks_failed')
  self.checkpoint()
  writer=load(self.dirs['owner']/'writer-result.json')
  owner_chunks=list(chunks(self.root,'owner'))
  if len(owner_chunks)!=self.owner_index or len(writer['segment_manifest'])!=self.owner_index:raise ValueError('rolling_owner_manifest_inventory')
  for expected,actual in zip(owner_chunks,writer['segment_manifest']):
   if any(expected[k]!=actual[k] for k in actual):raise ValueError('rolling_owner_manifest_binding')
  for stream in ('owner','journal','browser'):
   state=load(self.root/stream/'state.json')
   if state.get('closed') is not True or state.get('error') is not None or state.get('chunks')!=getattr(self,stream+'_index'):raise ValueError('incomplete_rolling_producer_close:'+stream)
   for row in self.join.validated[stream]:checked_path(self.dirs[stream],row)
  result=dict(schema='rolling-evidence-close-v1',complete=bool(passed),checkpoint=load(self.root/'checkpoint.json'),
   chunks=dict(owner=self.owner_index,journal=self.journal_index,browser=self.browser_index),observer_counters=self.observer_counters,
   evicted_bytes=self.join.evicted,quality_ns=self.join.quality_ns,
   retained_chunks={s:dict(count=len(rows),oldest_closed_ns=min((x['closed_ns'] for x in rows),default=None),newest_closed_ns=max((x['closed_ns'] for x in rows),default=None),tail_ns=max((x['closed_ns'] for x in rows),default=0)-min((x['closed_ns'] for x in rows),default=0)) for s,rows in self.join.validated.items()},
   original_ns=time.monotonic_ns())
  atomic(self.root/'close.json',result);return result
 def run(self):
  r=self.reader;r.records_iter=iter(self.owners())
  while True:
   row=next(chunks(self.root,'browser',self.browser_index),None)
   if row is None:
    self.poll();state=self.root/'browser/state.json'
    if state.exists() and load(state).get('closed') is True:break
    time.sleep(.02);continue
   p=checked_path(self.dirs['browser'],row);count=rawbytes=0
   with gzip.open(p,'rb') as source:
    for raw in source:
     sample=json.loads(raw);r.browser.process_row(sample);self.observe_browser_counters(sample);count+=1;rawbytes+=len(raw);self.check_negative()
     critical=critical_browser(sample,r.action_evidence,r.browser.row_count)
     if critical:self.critical.append(critical)
   if count!=row['records'] or rawbytes!=row['raw_bytes'] or row['last_sequence']!=r.browser.row_count:raise ValueError('browser_chunk_original_accounting')
   self.join.accept('browser',row);self.browser_index+=1;self.browser_raw_bytes+=rawbytes;self.browser_bytes+=row['bytes'];self.checkpoint()
  # Owner remains alive through its unchanged7350s deadline after browser7210s.
  r.advance_owner(2**63-1)
  deadline=time.monotonic()+60
  while not (self.root/'inputs-closed.json').exists():
   if time.monotonic()>deadline:raise ValueError('bounded_closed_inputs_wait_expired')
   self.poll();time.sleep(.02)
  self.closed_inputs=verify_closed_inputs(r.runtime.parent)
  self.checkpoint()
  return read_diagnostic(r,self) if self.diagnostic else r.run()


def read_diagnostic(r,online=None):
 """Same reader/oracles on the selected90s prefix; no formal G4 verdict."""
 from read_g4_campaign import need,_read_records_hashed,_read_gzip_jsonl_hashed,_verify_journal_originals
 r.diagnostic_seconds=90
 close=load(r.runtime/'preview-result.json');manifest=load(r.runtime/'qualification-manifest.json')
 producer=load(r.runtime/'originals/producer-result.json');writer=load(r.runtime/'originals/writer-result.json');browser=load(r.browser_dir/'browser-result.json')
 r.close=close;r.manifest=manifest
 r.action_evidence.event_action_ids=frozenset(aid for event in browser.get('events',[]) for key in ('loss_or_release_action_ids','tracking_restore_action_ids','fresh_grab_action_ids') for aid in event.get(key,[]))
 if online:journal=online.finish_journals(close)
 else:
  journal=_verify_journal_originals(r.runtime,close,r.retention,r.file_hashes,r.file_stats)
  r.records_iter=iter(_read_records_hashed(r.runtime/'originals',r.file_hashes,r.file_stats))
  for row,_ in _read_gzip_jsonl_hashed(r.browser_dir/'browser-originals.jsonl.gz',r.file_hashes,r.file_stats,byte_limit=r.retention['browser_uncompressed_limit_bytes']):r.browser.process_row(row)
  r.advance_owner(2**63-1)
 r.owner_checks['journal_original_integrity']=True
 need(r.record_buffer is None and r.pending_boundary_revision is None and not r.pending_captures and r.current_cycle_count==0,'complete_diagnostic_original_drains')
 need(producer.get('drained') is True,'complete_diagnostic_producer_drain')
 records,cleanup=r._verify_owner_close(close,manifest,producer,writer)
 timing=r.timing.finish(close['final_pacing_tail'],close)
 limits=r.timing_limits
 need(timing['supported_cycles']>0 and timing['supported_work_p99_ns']<=limits['p99_ns'] and timing['supported_work_max_ns']<=limits['work_ns'] and (timing['supported_start_max_ns'] or 0)<=limits['start_gap_ns'] and timing['passive_work_max_ns']<=100_000_000 and (timing['passive_start_max_ns'] or 0)<=100_000_000,'diagnostic_original_timing')
 need(browser.get('verdict')=='Pass diagnostic stimulus only' and browser.get('diagnostic_seconds')==90 and browser.get('g4_admission') is False,'exact_diagnostic_browser_result')
 need(browser.get('course_sha256')==sha(r.course_path) and browser.get('retention_sha256')==r.course['retention_source']['sha256'],'diagnostic_original_input_binding')
 need(r.browser.start_ns is not None and r.browser.end_ns-r.browser.start_ns>=90_000_000_000,'diagnostic_90s_original_motion')
 need(browser.get('fresh_grab_acks_per_arm')==dict(left=2,right=2) and browser.get('paired_tracking_recoveries')==1 and browser.get('paired_routine_regrabs')==0,'diagnostic_original_event_counts')
 event_detail=r._verify_events(browser,diagnostic=True)
 for aid in r.action_evidence.event_action_ids:
  need(r.action_evidence.accepted.get(aid,{}).get('client_admitted') is True,'diagnostic_original_recovery_client_admission')
 need(r.browser.last_state.get('stopped') is True and browser.get('stop_observed') is True,'diagnostic_terminal_stop')
 r._flush_motion_intervals(2**63-1,final=True);r._finalize_windows(r.origin_ns+92_000_000_000)
 windows=r.window_reports[:3]
 need(len(windows)==3 and all(all(row['checks'].values()) for row in windows),'diagnostic_three_original_motion_windows')
 owner_keys=[k for k,v in r.owner_checks.items() if k not in ('producer_writer_accounting','complete_physics_and_cycles','physics_advances_exact2ms','selected_timing_accounting','exact_owner_source_and_profile','exact_close_cleanup')]
 browser_keys=[k for k in r.browser.checks if k not in ('browser_source_duration_7210s','browser_input_source_duration_7210s','exact_event_schedule_and_recoveries','exact_fresh_grabs_per_arm','owner_generation_sequence_fresh','source_window_count','browser_full_display_rate','browser_full_display_notice_gaps')]
 need(all(r.owner_checks[k] is True for k in owner_keys) and all(r.browser.checks[k] is True for k in browser_keys),'diagnostic_existing_prefix_checks')
 resource_detail=r._read_resources(minimum_rows=90,minimum_span_ns=90_000_000_000)
 report=dict(schema='minimal-g4-recording-diagnostic-v1',scoped_pass=True,admission=False,g4_admission=False,
  verdict='Pass scoped90s recording diagnostic',retention_mode='rolling60' if online else 'full-original',
  source_motion_ns=r.browser.end_ns-r.browser.start_ns,formal_g4_required=dict(motion_seconds=7200,cold_starts=30,grabs_per_arm=100,recoveries=50),
  counts=dict(owner=r.record_serial,journal=journal['records'],browser=r.browser.row_count),timing=timing,windows=windows,events=event_detail,resources=resource_detail,
  original_per_arm_grab_onsets=r.motion_onsets,grab_onset_transition=r.grab_onset_transition,
  owner_global_motion={s:dict(eligible_ns=r.global_eligible_ns[s],low_speed_ns=r.global_low_ns[s],maximum_low_speed_run_ns=r.global_low_run_max[s]) for s in ('left','right')},
  grab_onset_window_accounting="Exact owner intervals assigned by current sample source midpoint; whole uncertain onset boundaries excluded from steady credit.",
  provenance=dict(course_sha256=sha(r.course_path),retention_sha256=sha(r.retention_path),source_files_sha256=manifest['source_files_sha256']),cleanup=cleanup,
  gaps=['This90s diagnostic does not establish full G4.','Evicted originals cannot be re-audited against a revised validator.'] if online else ['This90s diagnostic does not establish full G4.'])
 if online:report['rolling_close']=online.seal(True)
 return report
