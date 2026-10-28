"""Original acquired-input publication facts; never infer it from feedback/display.

Only explicit physical-state offers are counted as explicit heartbeats. Admitted
bound-TRUE poses are separate witnesses under POSE_STATE_BINDING_DECISION, not
silently substituted for the historical50ms explicit-heartbeat maximum. Current
S08 selects nominal50ms acquisition-driven emission and reports observed gaps;
original200ms authority is checked independently by the normal original reader.
"""
from pathlib import Path
import argparse,base64,collections,gzip,hashlib,json,pickle,sys,time

PHYSICAL={'tracking','grip','release','focus','neutral','b','y'}
def need(x,why):
 if not x:raise ValueError(why)
def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def packet(raw):
 p=json.loads(raw);need(type(p)is dict,'packet_dictionary');return p
def offered_original(p):
 if type(p)is not dict:raise ValueError('original_offer_packet')
 if set(p)=={'kind','encoding','history'}:
  need(p['kind']=='intent' and p['encoding']=='compact_original_history_v1','compact_original_offer_encoding')
  h=p['history'];need(type(h)is list and 1<=len(h)<=3,'compact_original_offer_count')
  originals=[]
  for text in h:
   need(type(text)is str and 1<=len(text)<=1600,'compact_original_offer_size')
   raw=base64.b64decode(text,validate=True)
   need(1<=len(raw)<=1200 and base64.b64encode(raw).decode()==text,'compact_original_offer_bytes')
   originals.append(raw)
  return originals[-1]
 need(set(p) in ({'kind','bytes'},{'kind','bytes','history'}),'original_offer_shape')
 return base64.b64decode(p['bytes'],validate=True)
def physical(sample,kind,side):
 if kind=='tracking':return sample['controllers'][side]['tracked']
 if kind in ('grip','release'):return sample['controllers'][side]['grip']
 return sample[kind]
def gaps(times):
 t=sorted(set(times));d=[b-a for a,b in zip(t,t[1:])]
 return dict(samples=len(t),minimum_gap_ns=min(d)if d else None,maximum_gap_ns=max(d)if d else None,
  worst_gap=None if not d else dict(before=t[max(range(len(d)),key=d.__getitem__)],after=t[max(range(len(d)),key=d.__getitem__)+1],gap_ns=max(d)),
  gaps_over50ms=sum(x>50_000_000 for x in d),examples_over50ms=[dict(before=a,after=b,gap_ns=b-a)for a,b in zip(t,t[1:])if b-a>50_000_000][:12])
def extract(rows):
 samples={};http={};markers={};counts=collections.Counter()
 for row in rows:
  need(row.get('kind')=='browser_snapshot','browser_snapshot_kind')
  for sample in row['samples']:
   ns=int(sample['source_ns']);need(ns not in samples or sample==samples[ns],'conflicting_original_acquisition');samples[ns]=sample
  for marker in row.get('markers',[]):markers[marker['name']]=int(marker['original_ns'])
  h=row['http'];need(h['end']==h['start']+len(h['rows']),'http_window_size')
  need(h.get('dropped',0)==0,'http_original_history_dropped')
  for i,event in enumerate(h['rows'],h['start']):
   need(i not in http or http[i]==event,'conflicting_original_http_row');http[i]=event
 need(samples and http,'nonempty_originals');need(sorted(http)==list(range(max(http)+1)),'http_original_history_gap')
 return samples,http,markers

def analyze(rows,admissions=()):
 samples,http,markers=extract(rows);explicit=collections.defaultdict(dict);offered={};bad=[];unjoined=[]
 for event in http.values():
  if event['kind']!='offer-receipt':continue
  raw=offered_original(event['packet']);p=packet(raw)
  if event.get('accepted')is not True:continue
  offered[hashlib.sha256(raw).hexdigest()]=p
  if p.get('kind')!='action' or p.get('action_type')not in PHYSICAL:continue
  ns=int(p['source_time_ns']);kind=p['action_type'];side=p['channel'];sample=samples.get(ns)
  # Pre-recorder bootstrap may exist; disclose rather than invent acquisition.
  if sample is None:
   need(ns<min(samples) or ns>max(samples),'publication_missing_internal_acquisition')
   unjoined.append(dict(source_ns=ns,kind=kind,side=side));continue
  need(type(p['payload']['pressed'])is bool,'typed_physical_state')
  need(p['payload']['pressed']==physical(sample,kind,side),'published_state_differs_from_acquisition')
  key=('grip'if kind=='release'else kind)+':'+side
  previous=explicit[key].get(p['action_id'])
  need(previous is None or previous==p,'changed_priority_retry_bytes')
  explicit[key][p['action_id']]=p
 bound=collections.defaultdict(list);adopted=0
 for row in admissions:
  if row.get('kind')!='intent' or row.get('admitted')is not True or row.get('state_witness_adopted')is not True:continue
  raw=bytes.fromhex(row['raw_hex']);p=packet(raw);need(hashlib.sha256(raw).hexdigest()in offered,'admitted_pose_not_in_original_offers')
  ns=int(p['source_time_ns']);sample=samples.get(ns);side=p['channel']
  need(sample is not None,'bound_pose_missing_original_acquisition')
  need(p.get('version')==2 and type(p.get('state_binding'))is list and len(p['state_binding'])==3 and all(type(x)is int and x>=0 for x in p['state_binding']),'exact_bound_true_version_generations')
  need(sample['focus']is True and sample['controllers'][side]['tracked']is True and sample['controllers'][side]['grip']is True,'bound_pose_not_acquired_true')
  context=(side,p['session_epoch'],p['grab_generation'],p['stop_generation'],p['calibration_revision'])
  bound[context].append(ns);adopted+=1
 metrics={key:gaps(int(p['source_time_ns'])for p in values.values())for key,values in explicit.items()}
 return dict(schema='state-publication-original-facts-v1',s08_admission=False,
  literal_explicit_heartbeat50ms='Incomplete: no explicit physical publications'if not metrics else
   'Fail'if any(m['gaps_over50ms']for m in metrics.values())else'Pass observed internal gaps only',
  publication20ms_status='Superseded: current S08 selects nominal50ms genuine-acquisition emission, not an independent20ms mechanism',
  current_publication_policy=dict(name='nominal50ms_genuine_acquisition_original200ms',hard_maximum_gap_ns=None,cadence_observations_only=True,original_integrity=bool(metrics)),
  acquired=gaps(samples),explicit_physical_publication=metrics,admitted_bound_TRUE_pose_contexts=[dict(context=list(k),**gaps(t))for k,t in bound.items()],
  admitted_bound_TRUE_pose_count=adopted,unjoined_explicit_bootstrap_count=len(unjoined),unjoined_explicit_bootstrap=unjoined[:12],
  limits='Metrics use same original browser clock; raw gaps are not receipt gaps or physical device attestation. No unobserved leading/trailing coverage or bound-pose-to-explicit-heartbeat substitution.',
  evidence_roles=dict(acquired='original source_ns and matching acquired boolean values',explicit='transport accepted offer of an explicit physical-state action; not executor ACK',bound='native admitted state_witness_adopted pose matched byte-for-byte to offered original and same acquired TRUE sample; existing domain owns exact edge/context validation',excluded=['feedback-receipt','ack-receipt','display notice','robot measured feedback','request completion']),markers=markers)

def native_admissions(directory):
 from teleop_v2.stream_recording import read_records
 streams={};out=[];count=0
 for serial,sid,raw in read_records(Path(directory)/'originals'):
  count+=1;need(serial==count,'native_original_serial_gap')
  if sid==0:streams[pickle.loads(raw)['stream']]=pickle.loads(raw);continue
  need(sid in streams,'native_original_unknown_stream')
  if streams[sid]['name']=='browser-actions':out.append(pickle.loads(raw))
 p=json.loads((Path(directory)/'originals/producer-result.json').read_text());w=json.loads((Path(directory)/'originals/writer-result.json').read_text())
 need(p['dropped']==0 and p['drained']is True and w['error']is None and p['offered']==p['published']==p['consumed']==p['written']==w['records']==count,'native_original_incomplete')
 return out,count

def main():
 a=argparse.ArgumentParser(description=__doc__);a.add_argument('run',type=Path);a.add_argument('--candidate',type=Path,required=True);a.add_argument('--output',type=Path,required=True);x=a.parse_args();sys.path.insert(0,str(x.candidate/'src'));start=time.monotonic();p=x.run/'browser/browser-originals.jsonl.gz';files=[p,x.run/'browser/browser-result.json',x.run/'runtime/qualification-manifest.json']+list((x.run/'runtime/originals').iterdir());before={str(f):digest(f)for f in files}
 with gzip.open(p,'rt')as f:rows=(json.loads(l)for l in f);admissions,count=native_admissions(x.run/'runtime');r=analyze(rows,admissions)
 r.update(original_native_records=count,original_inputs=before,reader_sha256=digest(__file__),elapsed_s=time.monotonic()-start)
 need(all(digest(f)==before[str(f)]for f in files),'original_input_changed')
 x.output.write_text(json.dumps(r,indent=2)+'\n');print(json.dumps({k:r[k]for k in ('literal_explicit_heartbeat50ms','publication20ms_status','admitted_bound_TRUE_pose_count','elapsed_s')}));return 0
if __name__=='__main__':raise SystemExit(main())
