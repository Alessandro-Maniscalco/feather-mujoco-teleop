"""Motor-off original four-stage stereo pixel detail, without motion authority."""
from pathlib import Path
import argparse,hashlib,json,os,sys,struct
import numpy as np
T=Path(__file__).resolve().parents[1];C=Path(os.environ.get('TELEOP_MINIMAL_TEST_CANDIDATE',str(T/'candidate')))
if not C.exists():C=T/'neck-follow/candidate'
sys.path[:0]=[str(C/'src'),str(T/'minimal')]
from teleop_v2.image_detail import CRITERIA,CRITERIA_SHA256,CHART_SHA256,FRAME_IDS,chart_rgb,rgba,selected_plan
from qualify_record import originals,js_proof

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def require(x,r):
 if not x:raise ValueError(r)
def safe_leaf(root,name):
 p=Path(root)/name;require(not Path(name).is_absolute() and '..' not in Path(name).parts and p.resolve().is_relative_to(Path(root).resolve()) and not p.is_symlink(),'exact_pixel_leaf');return p

def metrics(a,b):
 a=np.asarray(a,dtype=float)/255;b=np.asarray(b,dtype=float)/255;mse=float(np.mean((a-b)**2));ga=np.concatenate([np.diff(a,axis=0).ravel(),np.diff(a,axis=1).ravel()]);gb=np.concatenate([np.diff(b,axis=0).ravel(),np.diff(b,axis=1).ravel()]);rms=float(np.sqrt(np.mean(ga**2)));return dict(psnr_db=999. if mse==0 else float(-10*np.log10(mse)),gradient_nrmse=float(np.sqrt(np.mean((ga-gb)**2))/max(rms,1e-30)),source_gradient_rms=rms)

def read_pixels(runtime,native_pixels,operator_pixels,browser):
 runtime=Path(runtime);browser=Path(browser);close=json.loads((runtime/'preview-result.json').read_text());samples,actions,events,inventory=originals(runtime)
 require(samples,'complete_original_physics');require(all(b['physics_revision']==a['physics_revision']+1 and b['original_ns']>a['original_ns'] and abs(b['simulation_time_s']-a['simulation_time_s']-.002)<1e-10 for a,b in zip(samples,samples[1:])),'complete_advancing2ms_motor_off_originals');require(all(not r['flags']['operator_enabled'] and not r['flags']['acquired_support_enabled'] and not r['flags']['owner_support_enabled'] and np.all(r['actuator_force']==0) and all(a['mode']=='hold' for a in r['authority']) for r in samples),'every_original_motor_off_zero_force_no_pursuit')
 require(not any(r['kind']=='action' and (r.get('ack') or {}).get('accepted') and json.loads(bytes.fromhex(r['raw_hex']))['action_type']=='y' and json.loads(bytes.fromhex(r['raw_hex']))['payload']['pressed'] for r in actions),'no_Enable_admitted')
 manifest=runtime/'qualification-manifest.json';manifest_data=json.loads(manifest.read_text());require(manifest_data['source_files_sha256'] and all(sha(p)==h for p,h in manifest_data['source_files_sha256'].items()),'exact_source_manifest');require(close['rest_at_close'] is True and not close['cleanup_errors'] and not close['faults'],'owned_rest_and_cleanup');tables={};pins={str(manifest):sha(manifest)};source=np.frombuffer(rgba(chart_rgb()),np.uint8).reshape(400,1280,4);original_by_time={r['original_ns']:r for r in samples}
 for root,stages in ((Path(native_pixels),('renderer','native')),(Path(operator_pixels),('operator',))):
  manifest=root/'pixels.json';pins[str(manifest)]=sha(manifest);m=json.loads(manifest.read_text());require(m['complete'] is True and m['writer_closed'] is True and m['overflow']==0 and not m['failures'],'complete_bounded_stage_pixels');require(m['plan']['chart_sha256']==CHART_SHA256 and m['plan']['criteria_sha256']==CRITERIA_SHA256,'exact_existing_chart_and_criteria')
  for r in m['records']:
   stage=r['stage'];frame=r['metadata']['capture']['reference']['frame_id'];require(stage in stages and frame in FRAME_IDS and (stage,frame) not in tables,'unique_stage_frame');p=safe_leaf(root,r['file']);require(sha(p)==r['rgba_sha256'] and p.stat().st_size==400*1280*4,'exact_stage_pixel_bytes');pins[str(p)]=sha(p);data=np.frombuffer(p.read_bytes(),np.uint8).reshape(400,1280,4);require(np.all(data[:,:,3]==255),'opaque_exact_RGBA');tables[(stage,frame)]=(r,data)
   if stage=='renderer':
    witness=r['motor_off'];require(witness['original_ns']==int(r['metadata']['capture']['source']['original_ns']) and witness['original_ns'] in original_by_time,'renderer_original_motor_off_time');sample=original_by_time[witness['original_ns']];require(witness['physics_revision']==sample['physics_revision'] and witness['operator_enabled'] is False and witness['support_enabled'] is False and all(x==0 for x in witness['actuator_force']),'renderer_exact_motor_off_witness');require(np.array_equal(data,source),'renderer_exact_chart_bytes')
   if stage=='operator':
    packet=safe_leaf(root,r['packet_file']);require(sha(packet)==r['packet_sha256'],'original_operator_AVC_packet');pins[str(packet)]=sha(packet);raw=packet.read_bytes();magic,size=struct.unpack('>4sI',raw[:8]);header=json.loads(raw[8:8+size]);encoded=raw[8+size:];require(magic==b'AVC1' and header['frame']==r['metadata'] and header['rgb']['sha256']==hashlib.sha256(encoded).hexdigest() and header['rgb']['upstream_rgba_sha256']==r['rgba_sha256'] and header['rgb']['codec']=='avc1.42c020' and header['rgb']['bit_rate']==16000000 and header['rgb']['timestamp']==frame,'exact_original_AVC_header_payload_identity');r['_encoded_sha256']=header['rgb']['sha256']
 document=browser/'browser-image-detail.json';pins[str(document)]=sha(document);b=json.loads(document.read_text());require(b['verdict']=='Pass browser pixel capture component' and b['browser_closed'] is True,'actual_browser_copies_complete');states=[r['state'] for r in b['rows']+[b['terminal']]];require(all(not r['enabled'] and not r['granted'] for r in states) and len({json.dumps((r['stamp'],r['grabGenerations']),sort_keys=True) for r in states})==1,'no_browser_Enable_or_generation_change');terminal=b['terminal'];image=terminal['image'];require(image['complete'] is True and image['overflow']==0 and image['failures']==0 and image['pending']==0,'browser_original_pixel_completion')
 for r in image['records']:
  frame=r['frame_id'];require(0<=int(r['received_ns'])<=int(r['copy_started_ns'])<=int(r['copy_finished_ns'])<int(r['original_valid_until_ns']) and int(r['copy_finished_ns'])-int(r['copy_started_ns'])<=200_000_000,'original_browser_copy_deadline');p=browser/('browser-'+str(frame)+'.rgba');require(frame in FRAME_IDS and ('browser',frame) not in tables and sha(p)==r['rgba_sha256'],'exact_browser_pixel_bytes');pins[str(p)]=sha(p);data=np.frombuffer(p.read_bytes(),np.uint8).reshape(400,1280,4);tables[('browser',frame)]=(r,data)
 comparisons=[]
 for frame in FRAME_IDS:
  for stage in ('renderer','native','operator','browser'):require((stage,frame) in tables,'complete_three_samples_all_four_stages')
  reference=tables[('renderer',frame)][0]['metadata']['capture'];require(all(tables[(s,frame)][0]['metadata']['capture']==reference for s in ('native','operator','browser')),'same_exact_capture_all_stages')
  shown=[row for row in b['rows']+b.get('presentation_rows',[])+[terminal] if row.get('shown') and row['shown']['reference']==reference['reference']];require(shown,'original_selected_pixels_presented')
  for row in shown:
   now=int(row['original_ns']);lo,hi=js_proof(row['clock_proof']).bounds(int(reference['source']['original_ns']),now);require(hi<=now and now-lo<500_000_000 and int(row['shown']['presented_ns'])<=now<int(row['shown']['valid_until_ns']),'original_selected_capture_freshness')
  browser_receipt=tables[('browser',frame)][0]['receipt'];require(browser_receipt['encodedSha256']==tables[('operator',frame)][0]['_encoded_sha256'] and browser_receipt['upstreamRgbaSha256']==tables[('operator',frame)][0]['rgba_sha256'] and browser_receipt['lossy'] is True and browser_receipt['contentBinding']=='annexb-key-timestamp-v1','original_browser_decoded_AVC_lineage')
  for eye in (0,1):
   x=eye*640
   for region,(rx,ry,rw,rh) in CRITERIA['regions'].items():
    cut=lambda s:tables[(s,frame)][1][ry:ry+rh,x+rx:x+rx+rw,:3]
    for a,z,criterion in (('renderer','native','source_native'),('operator','browser','additional_avc'),('renderer','browser','source_browser')):
     m=metrics(cut(a),cut(z));g=CRITERIA['comparisons'][criterion];require(m['source_gradient_rms']>=CRITERIA['minimum_source_gradient_rms'] and m['psnr_db']>=g['minimum_psnr_db'] and m['gradient_nrmse']<=g['maximum_gradient_nrmse'],'per_eye_original_detail_'+criterion);comparisons.append(dict(frame=frame,eye=eye,region=region,comparison=criterion,**m))
   # Distinct coded eyes must match their own original chart, never swap.
   own=source[:,x:x+640,:3];other=source[:,640-x:1280-x,:3];pixel=tables[('browser',frame)][1][:,x:x+640,:3];require(np.mean((pixel.astype(float)-own)**2)<np.mean((pixel.astype(float)-other)**2),'decoded_eye_assignment')
 return dict(schema='minimal-motor-off-four-stage-pixels-v1',verdict='Pass scoped pixel component',g1_admission=False,criteria_sha256=CRITERIA_SHA256,chart_sha256=CHART_SHA256,comparisons=comparisons,input_sha256=pins,reader_sha256=sha(__file__),physics_intervals=len(samples),scope=__doc__)

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--runtime',type=Path,required=True);p.add_argument('--native-pixels',type=Path,required=True);p.add_argument('--operator-pixels',type=Path,required=True);p.add_argument('--browser',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 try:r=read_pixels(a.runtime,a.native_pixels,a.operator_pixels,a.browser)
 except (ValueError,KeyError,TypeError,OSError,struct.error) as e:r=dict(verdict='Incomplete or Fail',error=str(e),g1_admission=False)
 with a.output.open('x') as f:json.dump(r,f,indent=2);f.write('\n')
 print(json.dumps({k:v for k,v in r.items() if k not in ('comparisons','input_sha256')}));return int(not r['verdict'].startswith('Pass'))
if __name__=='__main__':raise SystemExit(main())
