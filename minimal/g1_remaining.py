"""Scoped non-timing G1 original readers and bounded actual-probe contract.

No launch, authority, G1, headset, optical or hardware admission is granted.
"""
from pathlib import Path
from dataclasses import asdict
import argparse,base64,bisect,collections,gzip,hashlib,json,os,pickle,shutil,subprocess,sys
import numpy as np
T=Path(__file__).resolve().parents[1]
CANDIDATE=Path(os.environ.get('TELEOP_MINIMAL_TEST_CANDIDATE',str(T/'neck-follow/candidate')))
if not CANDIDATE.exists():CANDIDATE=T/'neck-follow/candidate'
sys.path[:0]=[str(T/'minimal'),str(CANDIDATE/'src'),str(CANDIDATE/'tools')]
from teleop_v2.transport import ClockProof,decode_intent,to_domain_intent
from qualify_record import originals,load_browser
CONTEXT=('session_epoch','stop_generation','config_hash','model_hash','scene_revision','calibration_revision')
def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def same(a,b):return all(a[k]==b[k] for k in CONTEXT)
def checked(condition,reason):
 if not condition:raise ValueError(reason)
def section(checks,**details):return dict(verdict='Pass scoped component' if checks and all(checks.values()) else 'Fail',checks={k:bool(v) for k,v in checks.items()},**details)
def read_browser(path):
 with gzip.open(Path(path)/'browser-originals.jsonl.gz','rt') as f:return [json.loads(line) for line in f]

def clock_component(browser,candidate):
 previous=None;generation=None;expected=[];exchanges=[];errors=[];snapshot=[];cursor=0
 for row in browser:
  c=row['clocks'];checked(c['dropped']==0 and c['start']==cursor,'complete_original_clock_exchange_sequence')
  for e in c['exchanges']:
   checked(int(e['localSent'])<=int(e['localReceived']) and int(e['sourceReceived'])<=int(e['sourceSent']),'ordered_four_clock_timestamps')
   if generation!=e['generation']:previous=None;generation=e['generation']
   raw=ClockProof.from_exchange(e['epoch'],int(e['localSent']),int(e['sourceReceived']),int(e['sourceSent']),int(e['localReceived']),lifetime_ns=int(e['lifetime']),drift_ppm=e.get('driftPpm',100));p=raw.refine(previous);previous=p
   expected.append(dict(lower=str(p.offset_lower_ns),upper=str(p.offset_upper_ns),established=str(p.established_ns),expires=str(p.expires_ns)));exchanges.append(e)
   checked(p.offset_upper_ns-p.offset_lower_ns<=raw.offset_upper_ns-raw.offset_lower_ns,'refinement_widens_new_interval')
  cursor+=len(c['exchanges'])
  if previous is not None and row.get('clock_proof'):
   q=row['clock_proof'];snapshot.append(all(str(q[k])==expected[-1][k] for k in ('lower','upper','established','expires')))
 script="""import fs from 'node:fs';const {ClockProof}=await import(process.argv[1]);let prior=null,generation=null;const rows=JSON.parse(fs.readFileSync(0,'utf8')).map(e=>{if(generation!==e.generation){prior=null;generation=e.generation;}const p=new ClockProof(e).refine(prior);prior=p;return Object.fromEntries(['lower','upper','established','expires'].map(k=>[k,String(p[k])]));});process.stdout.write(JSON.stringify(rows));"""
 node=os.environ.get('TELEOP_NODE') or shutil.which('node')
 if not node:raise FileNotFoundError('Node required: set TELEOP_NODE or install node on PATH')
 result=subprocess.run([node,'--input-type=module','-e',script,(Path(candidate)/'operator/camera/rgb-view.mjs').resolve().as_uri()],input=json.dumps(exchanges),text=True,capture_output=True,timeout=10,check=True)
 js=json.loads(result.stdout)
 return section(dict(all_original_exchanges_retained=bool(exchanges),exact_python_js_agreement=js==expected,refinement_never_widens_new_interval=True,every_recorded_browser_proof_matches_original_exchange=bool(snapshot) and all(snapshot)),exchanges=len(exchanges),browser_clock_source_sha256=sha(Path(candidate)/'operator/camera/rgb-view.mjs'))

def lease_evidence(lease,generation,stamp,prior,grabs,stream,source,now):
 if lease is None or lease['pressed'] is not True or lease['edge'][0]!=generation or not same(lease['stamp'],stamp) or lease['source'].clock_epoch!=source.clock_epoch:return False
 def current(s):return s.valid(now,source.clock_epoch) and s.upper_age(now)<200_000_000
 if current(lease['source']):return True
 candidates=[lease['source']]
 for side,w in prior.items():
  if w['edges'].get(stream)==lease['edge'] and same(w['stamp'],stamp) and w['stamp']['grab_generation']==grabs[('left','right').index(side)]:
   if current(w['source']):return True
   candidates.append(w['source'])
 # Exact overlapping original TRUE edge may bridge only an intact generation.
 last=max(candidates,key=lambda s:s.original)
 return source.original>last.original and last.valid(source.latest_ns,source.clock_epoch) and source.latest_ns<min(last.earliest_ns+200_000_000,last.proof_expires_ns)

def state_component(actions,browser):
 proof=None;leases={};prior={};grabs=[0,0];errors=[];accepted=0;rejected=0;sources={int(s['source_ns']):s for r in browser for s in r.get('samples',[])}
 for row in actions:
  if row['kind']=='clock_proof':proof=ClockProof(**row['proof'])
  if row['kind']=='action' and row.get('ack'):
   grabs=[max(a,b) for a,b in zip(grabs,row['ack']['grab_generations'])]
   if not row['ack']['accepted']:continue
   w=json.loads(bytes.fromhex(row['raw_hex']));kind=w['action_type'];p=w['payload']
   if kind in ('tracking','grip','release','focus'):
    checked(proof is not None,'accepted_state_without_clock')
    stream=('grip' if kind=='release' else kind)+':'+w['channel'];leases[stream]=dict(pressed=p['pressed'],edge=(p['edge_generation'],p['edge_source_ns']),source=proof.map(w['source_time_ns'],row['received_ns']),stamp=row['ack']['stamp'])
  if row['kind']!='intent':continue
  w=decode_intent(bytes.fromhex(row['raw_hex']))
  if not row['admitted']:
   rejected+=1
   if row.get('state_witness_adopted'):errors.append(dict(sequence=w.sequence,reason='unadmitted_witness_renewal'))
   continue
  accepted+=1;checked(proof is not None,'admitted_pose_without_clock');intent=to_domain_intent(w,proof,row['received_ns'],expected_robot_id=w.robot_id,authenticated_participant=w.participant_id);stamp=asdict(intent.stamp);sample=sources.get(w.source_time_ns);edges={};names=('tracking:'+w.channel,'grip:'+w.channel,'focus:global');okay=w.state_binding is not None and row.get('state_witness_adopted') is True
  for name,generation in zip(names,w.state_binding or ()):
   lease=leases.get(name);fresh=lease_evidence(lease,generation,stamp,prior,grabs,name,intent.source,row['received_ns']);okay &= fresh
   if fresh:edges[name]=lease['edge']
  okay &= len(edges)==3 and sample is not None
  if sample is not None:okay &= sample['focus'] is True and sample['controllers'][w.channel]['tracked'] is True and sample['controllers'][w.channel]['grip'] is True
  if not okay:errors.append(dict(sequence=w.sequence,side=w.channel,source_ns=w.source_time_ns,reason='raw_existing_TRUE_edge_binding'))
  prior[w.channel]=dict(stamp=stamp,source=intent.source,edges=edges)
 return section(dict(original_v2_motion_exercised=accepted>=1,all_admitted_bindings_originally_proved=not errors,unadmitted_never_renews=not any(e['reason']=='unadmitted_witness_renewal' for e in errors)),admitted=accepted,rejected=rejected,errors=errors[:32],error_count=len(errors))

def batch_component(actions,samples):
 times=[r['original_ns'] for r in samples];pending=[];batches=[];errors=[]
 for row in actions:
  if row['kind']=='action':pending.append(row)
  if row['kind']!='ingress_batch':continue
  a,b=row['started_ns'],row['finished_ns'];okay=type(a)is int and type(b)is int and 0<=a<=b and row['actions']==len(pending)<=64 and all(a<=r['received_ns']<=b for r in pending) and bisect.bisect_left(times,a)==bisect.bisect_right(times,b)
  if not okay:errors.append(dict(batch=len(batches),reason='original_batch_or_plant_interleaving'))
  batches.append(row);pending=[]
 return section(dict(nonvacuous_batches=bool(batches),all_actions_bound_to_one_complete_batch=not errors and not pending,original_physics_clock_strict=bool(times) and all(b>a for a,b in zip(times,times[1:]))),batches=len(batches),errors=errors[:32])

def lag_component(actions,samples,boundaries):
 proof=None;head=[];body=[]
 for row in actions:
  if row['kind']=='clock_proof':proof=ClockProof(**row['proof'])
  if row['kind']!='action' or not (row.get('ack') or {}).get('accepted'):continue
  w=json.loads(bytes.fromhex(row['raw_hex']))
  if w['action_type'] not in ('head','body'):continue
  source=proof.map(w['source_time_ns'],row['received_ns']);(head if w['action_type']=='head' else body).append(dict(received=row['received_ns'],wire=w,source=source))
 fences={int(r[3]):int(r[2]) for r in boundaries};errors=[];count=collections.Counter();last={}
 for row in samples:
  if row['operation']['phase']=='parking':continue
  for grant in row['authority']:
   name=grant['group'];choices=head if name=='head' else body if name in ('torso','steering','wheels') else None
   if choices is None or grant['mode']!='pursuit' or grant['source'] is None:continue
   key=(grant['source']['original_ns'],grant['reference_revision'])
   if last.get(name)==key:continue
   last[name]=key;now=fences[row['physics_revision']];available=[x for x in choices if x['received']<=now];exact=[x for x in available if x['source'].original==grant['source']['original_ns']]
   okay=bool(exact and available)
   if okay:
    old=exact[-1];latest=available[-1];delta=latest['source'].original-old['source'].original;lag=(delta*1_000_000+999899)//999900;bound=60_000_000 if name=='head' else 40_000_000
    old_controls=old['wire']['payload'].get('controls');new_controls=latest['wire']['payload'].get('controls')
    unchanged=(name!='head' and same(old['wire'],latest['wire']) and old['wire']['clock_epoch']==latest['wire']['clock_epoch'] and (old_controls['right_stick'][1]==new_controls['right_stick'][1] if name=='torso' else old_controls['left_stick']==new_controls['left_stick']))
    okay=0<=lag and (lag<=bound or unchanged) and all(grant['source'][k]==asdict(old['source'])[k] for k in grant['source']) and now<old['source'].earliest_ns+200_000_000 and now<grant['deadline_ns']<=old['source'].earliest_ns+200_000_000
   if not okay:errors.append(dict(revision=row['physics_revision'],group=name,reason='exact_source_or_submitted_lag',lag_ns=lag if exact and available else None,old_controls=old['wire']['payload'].get('controls') if exact and available else None,latest_controls=latest['wire']['payload'].get('controls') if exact and available else None))
   count[name]+=1
 return section(dict(nonvacuous_head=head and count['head']>0,every_head_source_within60ms=not any(e['group']=='head' for e in errors),every_changed_body_source_within40ms=not any(e['group']!='head' for e in errors)),commits=dict(count),errors=errors[:32],error_count=len(errors))

def native_component(runtime,close):
 from handoff_accounting import reconcile_endpoint
 from g1_native_retirement import originals as retirement_facts
 route=close['route']['transport'];view=close['view'];endpoints=dict(route['latest_handoffs']);endpoints['view_rgb']=route['decoded_rgb_handoff'];endpoints['view_packet']=view['encoder']['packet_handoff'];errors={};summaries={}
 for name,receipt in endpoints.items():
  try:
   d=reconcile_endpoint(receipt,name,pose_history_policy=route['received_pose_history_policy'] if name.startswith('received_') else None,archive_root=Path(runtime)/'journal-archive');summaries[name]={k:d[k] for k in ('attempts','publications','copies','raw_overwrites','filtered','last_pending_retired_at_owned_close')}
  except (ValueError,KeyError,TypeError,IndexError) as e:errors[name]=str(e)
 counts=route['counters_snapshot']['native'];gateway=view['control']['counts'];checks=dict(complete_original_latest_evidence=not errors,all_seven_endpoints_present=len(endpoints)==7,native_original_action_ack_counts=counts['actions_received']==counts['acks_sent']==counts['acks_received']==counts['actions_sent']+counts['stops_sent'],original_pose_delivery_counts=all(counts[s+'_sent']==counts[s+'_received'] for s in ('left','right')),no_operator_offer_or_ack_loss=all(gateway[k]==0 for k in ('ack_losses','offer_losses','priority_offer_losses')),owner_control_journal_loss=all(close['route']['counts'][k]==0 for k in ('control_event_drops','timeline_drops','render_offer_drops','frame_offer_drops')),clean_sources=route['native_exit_code']==route['server_exit_code']==view['exit_code']==view['encoder']['exit_code']==0 and not any((route['native_forced'],route['server_forced'],view['forced'],view['encoder']['forced'])) and route['owned_ports_closed'],complete_operator_deliveries=view['delivery_evidence_dropped']==view['encoding_samples_dropped']==0 and view['failure'] is None and view['encoder']['failure'] is None)
 facts=retirement_facts(runtime);checks.update(facts['checks'])
 return section(checks,endpoints=summaries,errors=errors,retirements=facts['links'],native_counts=counts)

def read_normal(runtime,browser,candidate):
 runtime=Path(runtime);browser=Path(browser);close=json.loads((runtime/'preview-result.json').read_text());samples,actions,events,inventory=originals(runtime);rows=read_browser(browser);boundaries=inventory.pop('_boundaries');parts={}
 for name,call in [('clocks',lambda:clock_component(rows,candidate)),('raw_state_binding',lambda:state_component(actions,rows)),('owned_ingress_batch',lambda:batch_component(actions,samples)),('head_body_source_lag',lambda:lag_component(actions,samples,boundaries)),('native_identity_and_retirement',lambda:native_component(runtime,close))]:
  try:parts[name]=call()
  except (ValueError,KeyError,TypeError,FileNotFoundError,subprocess.SubprocessError) as e:parts[name]=dict(verdict='Incomplete',error=str(e))
 inputs=[*sorted((runtime/'originals').glob('*.tv2r')),*sorted((runtime/'journal-archive').glob('*')) ,runtime/'preview-result.json',browser/'browser-originals.jsonl.gz'];pins={str(p):sha(p) for p in inputs if p.is_file()}
 return dict(schema='minimal-g1-remaining-normal-v1',verdict='Pass scoped components' if all(p['verdict'].startswith('Pass') for p in parts.values()) else 'Fail or Incomplete',g1_admission=False,components=parts,input_sha256=pins,reader_sha256=sha(__file__),scope=__doc__,remaining=['Pixel eye/detail dedicated motor-off episode','Loss/recovery and owned-process death actual episodes','Rolling-entry exact original phase transition hook absent in current minimal originals'])

def read_short(runtime,browser):
 from qualify_record import inverse_marker
 from fault_probes import read_brake_intervals
 runtime=Path(runtime);browser=Path(browser);all_browser=read_browser(browser);rows=[r for r in all_browser if r.get('kind')=='browser_snapshot'];result=json.loads((browser/'browser-result.json').read_text());scenario=result['scenario'];samples,actions,events,inventory=originals(runtime);markers={m['name']:m for r in rows for m in r.get('markers',[])}
 checked(scenario in PROBES,'declared_short_scenario');checked('motion_start' in markers,'original_motion_marker')
 checked(scenario not in ('head-saturation','feedback-loss','worker-death','worker-stall-5','worker-stall-20','worker-stall-100','worker-stall-500'),'use_g1_fault_readback_for_new_scoped_scenario')
 begin=inverse_marker(markers['fault_begin']);checks={};details={}
 checks['complete_browser_histories']=all(r['frameHistory']['dropped']==r['http']['counts']['historyDropped']==r['clocks']['dropped']==r.get('rejectedStateDrops',0)==0 for r in rows)
 commands=[r for r in rows if r['phase'] in ('moving','fault','fresh_regrab_motion')];source_samples=[x for r in commands for x in r.get('samples',[]) if x.get('input_offered') is True];checks['six_second_commanded_motion']=sum(max(0.,(max(int(x['source_ns']) for x in r.get('samples',[]))-min(int(x['source_ns']) for x in r.get('samples',[])))/1e9) for r in commands if r.get('samples'))<=6 and result.get('commanded_motion_bound_s')==6
 before=max((r for r in samples if r['original_ns']<begin[0]),key=lambda r:r['original_ns']);finals=[i for i,r in enumerate(samples) if (i==len(samples)-1 or samples[i+1]['owner_cycle_index']!=r['owner_cycle_index']) and r['original_ns']<begin[0]]
 speeds=[]
 if len(finals)>=2:
  p0,p1=(samples[j] for j in finals[-2:]);wall=(p1['original_ns']-p0['original_ns'])/1e9
  for k in (0,1):
   def local(r):return np.asarray(r['base_world'][3:]).reshape(3,3).T@(np.asarray(r['wrists_world'][k,:3])-np.asarray(r['base_world'][:3]))
   speeds.append(float(np.linalg.norm(local(p1)-local(p0))/wall))
 checks['both_current_grants_present_at_trigger']=set(max((r for r in rows if int(r['original_ns'])<int(markers['fault_begin']['original_ns'])),key=lambda r:int(r['original_ns']))['state'].get('granted',[]))=={'left','right'}
 checks['both_arms_moving100mm_s_before_loss']=len(speeds)==2 and all(v>=.1 for v in speeds);details['moving_TCP_m_s']=speeds
 checks['base_moving150mm_s_before_loss']=float(np.linalg.norm(before['qvel'][:3]))>=.15
 if scenario.startswith('death-'):
  receipt=json.loads((browser/'injection-receipt.json').read_text());trigger=json.loads((browser/'trigger-ready.json').read_text());required=('scenario','pid','starttime_ticks','pidfd_verified','owned_service','signal','injected_ns','observed_dead_ns','owner_fence_ns','recognition_limit_ns','recognition_profile_sha256')
  checks['exact_root_owned_death_receipt']=all(k in receipt for k in required) and receipt['scenario']==trigger['scenario']==scenario and receipt['pidfd_verified'] is True and receipt['observed_dead_ns']>=receipt['injected_ns'] and receipt['owned_service'] is True
  trigger_ns=receipt['owner_fence_ns'];checks['owned_failure_recognition_declared']=0<=trigger_ns-receipt['injected_ns']<=receipt['recognition_limit_ns'] and len(receipt['recognition_profile_sha256'])==64;checks['no_pursuit_after_owned_failure_fence']=all(a['mode']!='pursuit' for r in samples if r['original_ns']>=trigger_ns for a in r['authority']);details['owned_injection']=receipt
 else:
  end=inverse_marker(markers['fault_end']);fault_rows=[r for r in rows if r['phase']=='fault'];checks['withholding_full_second']=int(markers['fault_end']['original_ns'])-int(markers['fault_begin']['original_ns'])>=1_000_000_000
  if scenario=='input-loss':
   checks['no_original_control_input_acquired_in_withheld_interval']=all(not x.get('input_offered',True) for r in fault_rows for x in r.get('samples',[]));checks['RGB_continues_during_input_loss']=len({json.dumps(r.get('shown',{}).get('reference'),sort_keys=True) for r in fault_rows})>=3
   deadlines=[a['deadline_ns'] for a in before['authority'] if a['mode']=='pursuit'];trigger_ns=max(deadlines) if deadlines else begin[1]+200_000_000
  elif scenario=='video-loss':
   checks['actual_frame_responses_withheld']=any(r.get('kind')=='withheld_actual_frame_response' for r in all_browser);checks['fresh_physical_inputs_continue_during_video_loss']=len([x for r in fault_rows for x in r.get('samples',[]) if x.get('input_offered')])>=10
   tail=fault_rows[-2:];checks['last_shown_capture_not_renewed']=len(tail)==2 and tail[0]['shown']['reference']==tail[1]['shown']['reference'];capture=tail[-1]['capture'];trigger_ns=int(capture['source']['original_ns'])+500_000_000
  elif scenario=='focus-loss':trigger_ns=begin[1]+65_000_000
  elif scenario=='state-negative':trigger_ns=begin[1]+200_000_000
  else:trigger_ns=end[1]
  if scenario=='state-positive':checks['bound_TRUE_pose_witness_preserves_grabs']=all(set(r['state']['granted'])=={'left','right'} for r in fault_rows) and any(r.get('rejectedStateCount',0)>0 for r in fault_rows)
  else:
   held=[r for r in rows if r['phase']=='recovered_held'];checks['held_grips_never_reacquire']=bool(held) and all(not r['state']['granted'] for r in held)
   checks['fresh_released_grips_acquire_again']=any(r['phase']=='fresh_regrab_motion' and set(r['state']['granted'])=={'left','right'} for r in rows)
   checks['no_ordinary_pursuit_after_original_expiry']=all(a['mode']!='pursuit' for r in samples if trigger_ns<=r['original_ns']<end[0] for a in r['authority'])
  details['trigger_ns']=trigger_ns
 if scenario!='state-positive':
  # Preserve complete2ms originals; use existing independent F11 braking law.
  converted=[dict(before_ns=int(b[2]),sample_ns=r['original_ns'],simulation_s=r['simulation_time_s'],revision=r['physics_revision'],q=r['body_measured'][0],v=r['body_measured'][1],a=r['body_measured'][2],effort=r['body_measured'][3],reference_q=r['body_reference'][0],reference_v=r['body_reference'][1],reference_a=r['body_reference'][2],authority={a['group']:a for a in r['authority']}) for r,b in zip(samples,inventory['_boundaries'])]
  details['braking']={}
  for side in ('left','right'):
   try:details['braking'][side]=read_brake_intervals(converted,trigger_ns=trigger_ns,side=side);checks[side+'_brake_and100ms_rest']=True
   except ValueError as e:details['braking'][side]=dict(error=str(e));checks[side+'_brake_and100ms_rest']=False
 checks['final_Stop_latched']=samples[-1]['flags']['stop_latched']
 return dict(schema='minimal-short-g1-original-v1',scenario=scenario,g1_admission=False,**section(checks,**details),reader_sha256=sha(__file__),original_browser_sha256=sha(browser/'browser-originals.jsonl.gz'),input_sha256={str(p):sha(p) for p in [*sorted((runtime/'originals').glob('*.tv2r')),runtime/'preview-result.json',browser/'browser-result.json']},remaining_obligations=['Complete head/body/wheel/root numerical and reference limits require the independent normal/dynamics reader on this episode','Process-death recovery/restart,200ms both-clock rest and terminal cancellation are separate obligations; this reader establishes only injected-death/fence/braking components','Exact selected recognition criteria need root review; receipt alone does not admit a new bound','Clock/state/native components must also read this short episode where applicable'])

PROBES={k:dict(commanded_motion_max_s=6,setup_max_s=20,live_max_s=60,analysis_max_s=30,scope='actual root-owned native/browser route required') for k in ('input-loss','video-loss','feedback-loss','head-saturation','worker-stall-5','worker-stall-20','worker-stall-100','worker-stall-500','worker-death','focus-loss','state-positive','state-negative','death-renderer','death-broker','death-operator','death-transport','death-encoder')}

def main():
 p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='command',required=True);n=sub.add_parser('read-normal');n.add_argument('--runtime',type=Path,required=True);n.add_argument('--browser',type=Path,required=True);n.add_argument('--candidate',type=Path,default=CANDIDATE);n.add_argument('--output',type=Path,required=True);short=sub.add_parser('read-short');short.add_argument('--runtime',type=Path,required=True);short.add_argument('--browser',type=Path,required=True);short.add_argument('--output',type=Path,required=True);q=sub.add_parser('probe-plan');q.add_argument('--output',type=Path,required=True);a=p.parse_args()
 try:r=read_normal(a.runtime,a.browser,a.candidate) if a.command=='read-normal' else read_short(a.runtime,a.browser) if a.command=='read-short' else dict(schema='minimal-g1-probe-plan-v1',probes=PROBES,g1_admission=False)
 except (ValueError,KeyError,TypeError,FileNotFoundError) as e:r=dict(verdict='Incomplete',error=str(e),g1_admission=False)
 with a.output.open('x') as f:json.dump(r,f,indent=2);f.write('\n')
 print(json.dumps(dict(verdict=r.get('verdict'),components={k:v['verdict'] for k,v in r.get('components',{}).items()},error=r.get('error'))));return int(r.get('verdict','Pass').startswith(('Fail','Incomplete')))
if __name__=='__main__':raise SystemExit(main())
