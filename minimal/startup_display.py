"""Independent original joined software-display startup; no admission authority."""
from pathlib import Path
import base64,gzip,hashlib,json,pickle
from teleop_v2.journal_archive import read_rows
from teleop_v2.stream_recording import read_records
from teleop_v2.transport import ClockProof
from teleop_v2.actions import decode_action
from qualify_record import frame_key,inverse_marker
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def need(v,s):
 if not v:raise ValueError(s)
def check_launch(origin,owner,service,ready,source_hash,*,historical=False,boot_id=None):
 need(origin['clock_domain']=='host-monotonic' and isinstance(origin['host_boot_id'],str) and bool(origin['host_boot_id']) and type(origin['started_ns']) is int and origin['started_ns']<=owner['at_ns']<=ready['original_ns'] and owner['scope_id']==service['scope_id'] and service['unit']=='teleop-v2-owner-'+owner['scope_id']+'.service','owned_original_launch_order_or_scope')
 if historical:need(owner['scope_id']==origin['scope_id'] and owner['owner_pid']==origin['process']['pid'],'historical_runner_owner_identity')
 else:need(origin['schema']=='minimal-owner-launch-witness-v1' and type(origin['runner_started_ns']) is int and origin['runner_started_ns']<=origin['started_ns'] and origin['source_before_sha256']==source_hash and origin['host_boot_id']==boot_id,'original_prelaunch_witness_binding')

def display_bounds(start,lo,hi):
 need(type(start)is int and type(lo)is int and type(hi)is int and 0<=start<=lo<=hi,'launch_display_order')
 return hi-start<=20_000_000_000

def check_presentation_history(actions,refused=()):
 ids={};sequences={}
 for _,_,_,wire,_ in actions:
  previous=ids.get(wire.action_id);need(previous is None or previous==wire,'presentation_action_identity_conflict')
  prior=sequences.get(wire.sequence);need(prior is None or prior==wire.action_id,'presentation_sequence_identity_conflict')
  ids[wire.action_id]=wire;sequences[wire.sequence]=wire.action_id
 for wire in refused:
  need(wire.action_id not in ids and wire.sequence not in sequences,'presentation_refusal_conflict')
  ids[wire.action_id]=wire;sequences[wire.sequence]=wire.action_id
 need(set(sequences)==set(range(1,len(sequences)+1)),'presentation_action_sequence_loss')

def check_browser_loss(row):
 need(not row.get('errors') and not row.get('probe_errors') and row['frameHistory']['dropped']==0 and row['frameRequests']['dropped']==0 and row['http']['counts']['historyDropped']==0 and row['clocks']['dropped']==0 and row['sessions']['eventsDropped']==0,'browser_history_loss')

def read_course(R,*,historical=False,latency_profile_name='local-v1'):
 from teleop_v2.latency_profile import latency_profile
 timing=latency_profile(latency_profile_name)
 R=Path(R).resolve();runtime=R/'runtime';origin_file=R/('runner-result.json' if historical else 'owner-launch.json')
 files=[origin_file,R/'source-before.json',R/'bootstrap-original.json',R/'browser/browser-originals.jsonl.gz',R/'browser/browser-result.json',runtime/'owner-start.json',runtime/'ready.json',runtime/'service-command.json',runtime/'preview-result.json',runtime/'originals/producer-result.json',runtime/'originals/writer-result.json',runtime/'journal-archive/manifest.json',*sorted((runtime/'originals').glob('*.tv2r')),*sorted((runtime/'journal-archive').glob('*.tv2j*'))]
 before={str(p):sha(p) for p in files};origin=json.loads(origin_file.read_text());owner=json.loads((runtime/'owner-start.json').read_text());service=json.loads((runtime/'service-command.json').read_text());ready=json.loads((runtime/'ready.json').read_text());bootstrap_response=json.loads(json.loads((R/'bootstrap-original.json').read_text())['raw_utf8']);bootstrap=bootstrap_response['bootstrap'];expected=bootstrap_response['expected'];st=bootstrap['stamp'];
 need(bootstrap.get('latency_profile','local-v1')==timing.name,'bootstrap_latency_profile_mismatch')
 check_launch(origin,owner,service,ready,sha(R/'source-before.json'),historical=historical,boot_id=None if historical else Path('/proc/sys/kernel/random/boot_id').read_text().strip())
 if not historical:
  command=service['command'];need(origin['preview_path'] in command and '--owner' in command and '--output' in command and str(runtime) in command,'original_prelaunch_preview_identity')
 src=json.loads((R/'source-before.json').read_text());launcher=next((p for p in src if p.endswith('/minimal/route_qualification.py')),None);need(launcher and sha(Path(launcher))==src[launcher] and (historical or origin['launcher_sha256']==src[launcher]),'original_launcher_source_mismatch')
 if not historical:need(src.get(str(Path(__file__).resolve()))==sha(Path(__file__)),'original_display_reader_source_mismatch')
 browser_result=json.loads((R/'browser/browser-result.json').read_text());need(browser_result['verdict']=='Pass browser stimulus' and not browser_result['errors'],'browser_original_run_incomplete')
 rows=[];proofs={};prev={};clock_count=0;decode_count=0;decode={};captures={};draws={};last=-1;last_generation=-1
 with gzip.open(R/'browser/browser-originals.jsonl.gz','rt') as f:
  for line in f:
   row=json.loads(line);now=int(row['original_ns']);need(now>last,'browser_time_order');last=now
   check_browser_loss(row)
   fh=row['frameHistory'];need(fh['start']==decode_count and fh['end']==decode_count+len(fh['rows']),'decode_history_gap');decode_count=fh['end']
   clocks=row['clocks'];need(clocks['start']==clock_count,'clock_history_gap');clock_count+=len(clocks['exchanges'])
   for e in clocks['exchanges']:
    g=e['generation'];need(type(g)is int and g>=last_generation,'clock_exchange_generation_order');last_generation=g;p=ClockProof.from_exchange(e['epoch'],int(e['localSent']),int(e['sourceReceived']),int(e['sourceSent']),int(e['localReceived']),lifetime_ns=int(e['lifetime']),drift_ppm=int(e.get('driftPpm',100))).refine(prev.get(g));prev[g]=p;proofs[(g,p.established_ns)]=p
   for item in fh['rows']:
    k=frame_key(item['reference']);need(k not in decode,'duplicate_decode_reference');decode[k]=item
   for item in row['captures']:
    k=frame_key(item['capture']['reference']);
    if k in captures:need(captures[k]==item['capture'],'conflicting_capture')
    captures[k]=item['capture']
   for item in row['draws']:
    if item['displayed']:draws.setdefault(frame_key(item['reference']),[]).append((item,row))
   rows.append(row)
 need(rows and decode and draws,'empty_browser_originals')
 receipt=json.loads((runtime/'preview-result.json').read_text())['route']['transport']['decoded_rgb_handoff']['producer'];need(receipt['complete'] is True and receipt['counters']['dropped']==0,'capture_journal_incomplete');journal={}
 for item in read_rows(receipt,runtime/'journal-archive'):
  if item[0]!='offer':continue
  need(len(item)==12,'capture_row_shape');j=item[11];k=frame_key(j['metadata']['capture']['reference']);need(k not in journal,'duplicate_journal_capture');journal[k]=j
 streams={};count=0;actions=[];capture_epochs={}
 for serial,sid,raw in read_records(runtime/'originals'):
  count+=1;need(serial==count,'original_serial_gap')
  if sid==0:
   d=pickle.loads(raw);need(d['stream'] not in streams,'duplicate_stream');streams[d['stream']]=d['name'];continue
  need(sid in streams,'unregistered_original_stream')
  if streams[sid]=='capture-native-route':
   event=pickle.loads(raw)
   if event.get('kind')=='capture_revision':capture_epochs[event['capture_epoch']]=event
   continue
  if streams[sid]!='browser-actions':continue
  event=pickle.loads(raw)
  if event.get('kind')!='action' or not event.get('raw_hex'):continue
  wire=decode_action(bytes.fromhex(event['raw_hex']))
  if wire.action_type!='presentation' or wire.presented_frame is None:continue
  need(wire.stamp.session_epoch==st['session_epoch'] and wire.clock_epoch==bootstrap['clock_epoch'] and wire.stamp.config_hash==st['config_hash'] and wire.stamp.model_hash==st['model_hash'],'action_identity_mismatch')
  ref=wire.presented_frame.reference;k=(ref.epoch,ref.frame_id,ref.profile_hash)
  actions.append((wire.presented_frame.presented_ns,serial,k,wire,event))
 prod=json.loads((runtime/'originals/producer-result.json').read_text());writer=json.loads((runtime/'originals/writer-result.json').read_text());need(prod['dropped']==0 and prod['drained'] is True and writer['error'] is None and prod['offered']==prod['published']==prod['consumed']==prod['written']==writer['records']==writer['last_sequence']==count,'original_stream_incomplete')
 refused=[]
 for row in rows:
  for event in row['http']['rows']:
   if event.get('kind')!='local-action-rejection':continue
   wire=decode_action(base64.b64decode(event['packet']['bytes'],validate=True))
   if wire.action_type!='presentation':continue
   need(event.get('priority') is False and event.get('reason')=='action_capacity' and wire.source_time_ns<=int(event['observed_ns']) and wire.stamp.session_epoch==st['session_epoch'] and wire.stamp.config_hash==st['config_hash'] and wire.stamp.model_hash==st['model_hash'] and wire.clock_epoch==bootstrap['clock_epoch'],'presentation_refusal_original_binding')
   refused.append(wire)
 check_presentation_history(actions,refused)
 for presented,serial,key,wire,event in sorted(actions,key=lambda x:(x[0],x[1])):
  if key not in decode or key not in captures or key not in journal:continue
  dec=decode[key];cap=captures[key];j=journal[key];epoch=capture_epochs.get(key[0])
  if epoch is None or epoch['session_epoch']!=st['session_epoch'] or epoch['config_hash']!=st['config_hash'] or epoch['model_hash']!=st['model_hash']:continue
  if cap['model_hash']!=expected['model'] or cap['mount_hash']!=expected['mount'] or key[2]!=expected['profile']:continue
  if any(cap[side]['width']!=640 or cap[side]['height']!=400 for side in ('left','right')):continue
  if j['metadata']['schema']!='stereo-rgb-v1' or j['metadata']['capture']!=cap:continue
  rgba=dec['upstreamRgbaSha256'] if dec.get('lossy') is True else dec['decodedSha256']
  if rgba!=j['rgba_sha256'] or int(dec['decodeNs'])!=int(j['decode_ns']) or str(dec['originalNs'])!=str(cap['source']['original_ns']):continue
  if not wire.presented_frame.presented_ns<=wire.source_time_ns<wire.presented_frame.valid_until_ns:continue
  for draw,row in draws.get(key,[]):
   finished=int(draw['finished_ns']);observed=int(row['original_ns']);cp=row.get('clock_proof')
   if cp is None or not(int(dec['receivedNs'])<=finished<=presented<=observed<int(wire.presented_frame.valid_until_ns)):continue
   proof=proofs.get((dec['generation'],int(cp['established'])))
   if proof is None or (proof.clock_epoch,proof.offset_lower_ns,proof.offset_upper_ns,proof.expires_ns,proof.drift_ppm)!=(cp['epoch'],int(cp['lower']),int(cp['upper']),int(cp['expires']),int(cp['drift'])):continue
   if not(proof.established_ns<=presented<=observed<=proof.expires_ns) or cp['epoch']!='local-monotonic' or cap['source']['clock_epoch']!=cp['epoch']:continue
   early,late=proof.bounds(int(cap['source']['original_ns']),presented)
   if not (0<=early<=int(dec['receivedNs']) and late<=presented and presented-early<timing.video_ns):continue
   lo,hi=inverse_marker({'original_ns':str(presented),'clock_proof':cp},observed_ns=observed)
   if not 0<=origin['started_ns']<=lo<=hi:continue
   need(all(sha(Path(p))==h for p,h in before.items()),'input_drift')
   return {'status':'historical diagnostic only' if historical else 'scoped display startup original check','frame_reference':key,'action_id':wire.action_id,'action_serial':serial,'source_time_ns':wire.source_time_ns,'presented_ns':presented,'draw_finished_ns':finished,'owner_clock_bounds_ns':[lo,hi],'launch_origin_ns':origin['started_ns'],'owner_start_ns':owner['at_ns'],'elapsed_conservative_bounds_ns':[lo-origin['started_ns'],hi-origin['started_ns']],'upper_at_most_20s':display_bounds(origin['started_ns'],lo,hi),'browser_snapshots':len(rows),'decodes':decode_count,'clock_exchanges':clock_count,'presentation_actions':len(actions),'scope':'Earliest joinable among observed draws and genuinely received presentation actions, including batched actions. No claim about unrecorded first display, G1 admission, optical presentation or actual headset performance.','inputs_sha256':before}
 raise ValueError('no_complete_joinable_qualified_display_original')
