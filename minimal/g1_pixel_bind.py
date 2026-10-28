"""Re-evaluate individual pixel predicates with exact unchanged media dependencies.

Original report/failures stay immutable. Three historical minimal launch/control
files changed, so full-source equality is NOT claimed. Reuse is only for original
motor-off pixel content/lineage/force observations, with every original assertion
recomputed. This module cannot provide current owner startup or timing admission.
"""
from pathlib import Path
import argparse,collections,hashlib,json,sys
from g1_bind_current import C,V,read,write,pin,local,exact_files,hashes

def run(root,out):
 root=Path(root);out=Path(out);old=read(root/'image-detail-v1/runtime/qualification-manifest.json');current=read(root/'full-route-v6/runtime/qualification-manifest.json');prior=read(root/'image-detail-v1/pixel-readback-v2.json')
 changed={k:dict(old=old['source_files_sha256'].get(k),current=v) for k,v in current['source_files_sha256'].items() if old['source_files_sha256'].get(k)!=v}
 allowed={str(__import__('g1_bind_current').CANON/'minimal'/name) for name in ('attended.py','preview.py','runtime.py')}
 deps_equal=old['candidate']['files']==current['candidate']['files'] and old['candidate']['runtime_artifacts']==current['candidate']['runtime_artifacts'] and all(old['candidate'][k]==current['candidate'][k] for k in ('dependencies','python','platform'))
 media_exact=bool(old['source_files_sha256']) and all(local(k).is_file() and hashlib.sha256(local(k).read_bytes()).hexdigest()==v for k,v in old['source_files_sha256'].items() if k not in allowed)
 identity=deps_equal and media_exact and set(changed)<=allowed and hashes(prior['input_sha256']) and hashlib.sha256((V/'minimal/g1_pixels.py').read_bytes()).hexdigest()==prior['reader_sha256']
 sys.path[:0]=[str(C/'src'),str(V/'minimal')]
 import g1_pixels
 observed=collections.defaultdict(list);original=g1_pixels.require
 def checked(value,reason):
  # Explicit relevant-dependency reuse is the sole source assertion substitution.
  # Original complete-source equality result is preserved below, never relabeled.
  if reason=='exact_source_manifest':value=identity
  observed[reason].append(bool(value))
  original(value,reason)
 g1_pixels.require=checked;error=None
 try:
  report=g1_pixels.read_pixels(root/'image-detail-v1/runtime',root/'image-detail-v1/runtime/transport/image-detail/native',root/'image-detail-v1/runtime/transport/image-detail/operator',root/'image-detail-v1/browser')
 except Exception as e:report=None;error=type(e).__name__+': '+str(e)
 finally:g1_pixels.require=original
 groups={
 'source_manifest':('exact_source_manifest',),'scene_profile':('exact_existing_chart_and_criteria','renderer_exact_chart_bytes'),
 'codec_pins':('exact_original_AVC_header_payload_identity',),'complete_samples':('complete_three_samples_all_four_stages',),
 'same_capture':('same_exact_capture_all_stages',),'renderer_exact_bytes':('renderer_exact_chart_bytes','exact_stage_pixel_bytes','renderer_exact_motor_off_witness'),
 'native_exact_bytes':('exact_stage_pixel_bytes',),'browser_exact_bytes':('exact_browser_pixel_bytes',),
 'original_decode':('original_browser_decoded_AVC_lineage','decoded_eye_assignment'),
 'presentation':('original_selected_pixels_presented',),'original_freshness':('original_selected_capture_freshness','original_browser_copy_deadline'),
 'disabled_support_off':('every_original_motor_off_zero_force_no_pursuit',),'zero_force':('every_original_motor_off_zero_force_no_pursuit','renderer_exact_motor_off_witness'),
 'no_enable':('no_Enable_admitted',),'no_generation_change':('no_browser_Enable_or_generation_change',),
 'no_overflow':('complete_bounded_stage_pixels','browser_original_pixel_completion'),
 'per_eye_detail':('per_eye_original_detail_source_native','per_eye_original_detail_additional_avc','per_eye_original_detail_source_browser','decoded_eye_assignment'),
 'cleanup':('owned_rest_and_cleanup','actual_browser_copies_complete')}
 checks={k:error is None and all(bool(observed[r]) and all(observed[r]) for r in reasons) for k,reasons in groups.items()}
 checks['pixel_reuse_identity']=identity
 result=dict(schema='minimal-g1-pixel-individual-components-v1',checks=checks,error=error,g1_admission=False,original_report=pin(root/'image-detail-v1/pixel-readback-v2.json','/checks/unused'),original_inputs=prior['input_sha256'],reader_sha256=prior['reader_sha256'],adapter_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),observations={k:dict(count=len(v),all_true=all(v)) for k,v in observed.items()},source_reuse=dict(changed_launch_control_files=changed,unchanged_candidate_native_dependencies=deps_equal,unchanged_media_sources=media_exact,full_original_manifest_matches_current=not changed,scope=__doc__),startup_readiness='Incomplete: original pixel reader does not assert first shown-ready <=15s; do not infer it from content success',comparisons=None if report is None else report['comparisons'])
 write(out,result);print(json.dumps(dict(checks=checks,error=error)));return result

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();r=run(a.root,a.output);return int(r['error'] is not None or not all(r['checks'].values()))
if __name__=='__main__':raise SystemExit(main())
