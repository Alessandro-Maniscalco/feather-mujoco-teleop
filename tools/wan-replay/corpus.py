"""Strict joins from the retained public TCP series to synthetic replay slots."""
from pathlib import Path
from decimal import Decimal
import hashlib,json,re

CADENCE=25_000_000

def sha(raw):return hashlib.sha256(raw).hexdigest()
def need(value,why):
 if not value:raise ValueError(why)
def load_series(summary_path,summary_hash):
 path=Path(summary_path).resolve();raw=path.read_bytes();need(sha(raw)==summary_hash,'series summary digest')
 summary=json.loads(raw);series=summary['protocols']['TCP'];batches=series['batches'];need(len(batches)==48 and series['sent']==series['received']==768 and series['missing']==0,'selected complete 768-series')
 network=path.parent.parent;rows=[];seen_paths=set();seen_ids=set()
 for batch in batches:
  rel=Path(batch['path']);need(not rel.is_absolute() and '..' not in rel.parts and rel.parts[:2]==('public','series'),'original batch path');src=(network/rel).resolve();need(src.parent==(path.parent/'series').resolve() and str(src) not in seen_paths,'unique original batch');seen_paths.add(str(src));data_raw=src.read_bytes();need(sha(data_raw)==batch['sha256'],'original batch digest')
  data=json.loads(data_raw);need(data.get('id')==batch['id'] and data['id'] not in seen_ids,'batch id');seen_ids.add(data['id']);need(data.get('status')=='finished' and data['measurementOptions']['protocol']=='TCP' and data['measurementOptions']['port']==443 and data['target']==summary['fixed_target'],'selected TCP measurement')
  need(len(data['results'])==1,'one provider probe');record=data['results'][0];probe=record['probe'];res=record['result'];stats=res['stats'];need(probe['city']=='Manila' and probe['country']=='PH' and res['status']=='finished' and res['resolvedAddress']==summary['fixed_target'],'probe and target identity')
  need(type(stats['total']) is int and stats['total']==stats['rcv']==16 and stats['loss']==0 and batch['sent']==batch['received']==16 and batch['missing_seq']==[],'complete batch outcomes')
  text=res['rawOutput'];need('DIFFERENT ADDRESS' not in text,'foreign response');matches=re.findall(r'tcp_conn=(\d+)\s+time=(\d+(?:\.\d+)?)\s+ms',text);timings=res['timings'];need(len(matches)==len(timings)==16,'raw/structured sample count')
  for i,((seq,ms),timing) in enumerate(zip(matches,timings),1):
   need(int(seq)==i and Decimal(ms)==Decimal(str(timing['rtt'])),'raw/structured sample identity');v=Decimal(ms)*1_000_000;need(v==v.to_integral_value() and 0<=v<=60_000_000_000,'bounded exact nanoseconds')
   rows.append({'slot':len(rows),'source_batch_path':str(src),'source_batch_sha256':batch['sha256'],'source_measurement_id':data['id'],'source_probe_index':0,'source_seq':i,'rtt_ns':int(v)})
 need(len(rows)==768 and max(r['rtt_ns'] for r in rows)==204_000_000,'expected retained range')
 return rows

def samples(trace):
 need(set(trace)=={'path','sha256','source','assumed_cadence_ns','variant'} and trace['source']=='public-tcp-series-v1' and trace['assumed_cadence_ns']==CADENCE and trace['variant'] in ('all768','worst204'),'series trace selection')
 rows=load_series(trace['path'],trace['sha256']);selected=rows if trace['variant']=='all768' else [next(r for r in rows if r['rtt_ns']==204_000_000)]
 samples=[(i*CADENCE,r['rtt_ns'],r['slot']+1) for i,r in enumerate(selected)]
 counts={'sends':768,'receives':768,'unanswered':0,'source_batches':48,'selected_samples':len(samples),'selected_max_ns':204_000_000,'summary_sha256':trace['sha256'],'protocol':'TCP','timing_scope':'TCP connection establishment; slot cadence and one-way split assumed','assumed_cadence_ns':CADENCE,'variant':trace['variant']}
 return samples,counts
