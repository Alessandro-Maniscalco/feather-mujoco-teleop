"""Independent scoped head/feedback/worker/death and cleanup readback.

This does not substitute for all applicable dynamics/media/timing clauses or
complete death recovery. Root must compose those exact semantic components.
"""
from pathlib import Path
import argparse,gzip,json,sys
import numpy as np
T=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(T/'minimal'),str(T/'candidate/src'),str(T/'candidate/tools')]
from g1_remaining import sha,read_browser,section
from qualify_record import originals,inverse_marker
from teleop_v2.body_groups import INDICES

def peer_after_feedback_expiry(samples,receipt):
 """Initial healthy quarter-second cannot prove independent outage behavior."""
 peer=next((s for s in ('left','right') if s not in receipt['sides']),None)
 if peer is None:return None
 start=max(min(t['earliest_ns'] for t in receipt['last_delivered'][s]['field_times'])+250_000_000 for s in receipt['sides'])
 rows=[r for r in samples if start<=r['original_ns']<receipt['deadline_ns']]
 return dict(peer=peer,start_ns=start,end_ns=receipt['deadline_ns'],samples=len(rows),pursuit_samples=sum(a['group']==peer and a['mode']=='pursuit' for r in rows for a in r['authority']))

def cleanup(runtime):
 runtime=Path(runtime);owner=json.loads((runtime/'owner-close.json').read_text());manager=json.loads((runtime/'manager-cleanup.json').read_text());result=json.loads((runtime/'preview-result.json').read_text())
 return section(dict(exact_owner_manager_scope=owner['scope_id']==manager['scope_id'],every_registered_child_exited=owner['all_registered_children_exited'] is True and all(r['alive'] is False and r['exit_code'] is not None for r in owner['registered_children']),original_manager_reaped=manager['reaper']=='systemd user manager; no fixture reaping',original_scoped_shared_cleanup=manager['shared_cleanup_complete'] is True and not manager['errors'],measured_supported_rest=result['rest_at_close'] is True,clean_owner_teardown=not result.get('cleanup_errors')),input_sha256={str(p):sha(p) for p in (runtime/'owner-close.json',runtime/'manager-cleanup.json',runtime/'preview-result.json')})

def read(runtime,browser,criteria=None):
 runtime=Path(runtime);browser=Path(browser);samples,actions,events,inv=originals(runtime);rows=[r for r in read_browser(browser) if r.get('kind')=='browser_snapshot'];result=json.loads((browser/'browser-result.json').read_text());case=result['scenario'];markers={m['name']:m for r in rows for m in r.get('markers',[])};checks={};details={};components={}
 checks['original_two_ms_samples_nonempty']=bool(samples)
 checks['complete_browser_original_histories']=all(r['frameHistory']['dropped']==r['http']['counts']['historyDropped']==r['clocks']['dropped']==0 for r in rows)
 checks['source_command_ceiling_six_seconds']=result.get('commanded_motion_bound_s')==6 and not any(r.get('probe_errors') for r in rows)
 if case=='head-saturation':
  pitch=INDICES['head'].start+1;start=inverse_marker(markers['head_saturation_start']);stop=inverse_marker(markers['b_pressed']);active=[r for r in samples if start[1]<=r['original_ns']<stop[0]];q=np.asarray([r['body_measured'][0][pitch] for r in active]);v=np.asarray([r['body_measured'][1][pitch] for r in active]);ref=np.asarray([r['body_reference'][0][pitch] for r in active]);profile=criteria or {};limits=profile.get('head_pitch_limits_rad');tolerance=profile.get('head_clip_tolerance_rad');checks['explicit_pinned_head_limits_and_tolerance']=isinstance(limits,list) and len(limits)==2 and tolerance is not None
  if checks['explicit_pinned_head_limits_and_tolerance']:
   lo,hi=limits;checks['both_measured_clips_reached']=len(q)>0 and q.min()<=lo+tolerance and q.max()>=hi-tolerance;checks['reference_keeps_declared_limits']=len(ref)>0 and ref.min()>=lo and ref.max()<=hi
  checks['useful_measured_reversal_both_directions']=len(v)>0 and v.min()<-.02 and v.max()>.02;details.update(measured_pitch_range=[float(q.min()),float(q.max())] if len(q) else None)
 else:
  begin=inverse_marker(markers['fault_begin']);before=max((r for r in rows if int(r['original_ns'])<int(markers['fault_begin']['original_ns'])),key=lambda r:int(r['original_ns']));checks['both_current_grants_at_injection']=set(before['state'].get('granted',[]))=={'left','right'}
  checks['both_arms_reference_moving_at_injection']=all(np.max(np.abs(max((r for r in samples if r['original_ns']<begin[0]),key=lambda r:r['original_ns'])['body_reference'][1][INDICES[s]]))>=.02 for s in ('left','right'))
  receipt=json.loads((browser/'injection-receipt.json').read_text());details['injection']=receipt
  if case=='feedback-loss':
   evidence=browser/'feedback-originals';r=json.loads((evidence/'receipt.json').read_text());path=evidence/'withheld-originals.jsonl.gz'
   with gzip.open(path,'rt') as f:withheld=[json.loads(line) for line in f]
   checks['exact_original_feedback_file']=sha(path)==r['originals_sha256'] and len(withheld)==r['withheld'] and not r['overflow'];checks['full_one_second_delivery_outage']=r['deadline_ns']-r['begin_ns']==1_000_000_000 and r['restored_ns']>=r['deadline_ns'];checks['selected_sides_only_original_times']=bool(withheld) and all(x['delivered'] is False and x['original']['channel'] in r['sides'] and len(x['original']['field_times'])==3 for x in withheld);checks['original_feedback_delivery_callable_restored']=r['restored'] is True
   held=[x for x in rows if x['phase']=='recovered_held'];checks['held_affected_grip_does_not_auto_rearm']=bool(held) and all(not any(s in x['state'].get('granted',[]) for s in r['sides']) for x in held);checks['fresh_deliberate_regrab_after_restoration']=any(x['phase']=='fresh_regrab_motion' and set(x['state'].get('granted',[]))=={'left','right'} for x in rows)
   for side in r['sides']:
    times=r['last_delivered'][side]['field_times'];deadline=min(x['earliest_ns'] for x in times)+250_000_000
    checks[side+'_no_pursuit_after_original250ms']=all(a['mode']!='pursuit' for sample in samples if deadline<=sample['original_ns']<r['restored_ns'] for a in sample['authority'] if a['group']==side)
   peer=next((s for s in ('left','right') if s not in r['sides']),None)
   if peer:
    proof=peer_after_feedback_expiry(samples,r);details['peer_after_original_feedback_expiry']=proof
    checks['unaffected_peer_has_independent_pursuit']=proof['samples']>0 and proof['pursuit_samples']>0
   faultrows=[r for r in rows if r['phase']=='fault'];checks['physical_input_and_presentations_continue']=sum(x.get('input_offered') is True for r in faultrows for x in r.get('samples',[]))>=10 and len({json.dumps(r.get('shown',{}).get('reference'),sort_keys=True) for r in faultrows})>=3
  else:
   checks['verified_exact_owned_pidfd_fault']=receipt.get('pidfd_verified') is True and receipt.get('owned_service') is True and receipt.get('pid') is not None and receipt.get('starttime_ticks') is not None
   if case.startswith('worker-stall-'):
    checks['exact_bounded_worker_stall']=receipt['role'] in ('ik-left','ik-right') and receipt['signal']=='STOP' and receipt['stall_ms']==int(case.rsplit('-',1)[1]) and receipt['resumed_ns']>=receipt['injected_ns']
   else:checks['exact_owned_death_observed']=receipt['signal']=='KILL' and receipt['observed_dead_ns']>=receipt['injected_ns']
   limit=(criteria or {}).get('recognition_limit_ns',{}).get(case);checks['recognition_limit_originally_declared']=type(limit) is int and limit>0
   fenced=next((r for r in samples if r['original_ns']>=receipt['injected_ns'] and (r['flags']['stop_latched'] or not r['flags']['healthy'])),None)
   if case=='worker-death':
    side=receipt['role'].removeprefix('ik-');peer='right' if side=='left' else 'left';checks['worker_role_is_exact_arm']=side in ('left','right');checks['peer_independent_pursuit_after_dead_side']=any(a['group']==peer and a['mode']=='pursuit' for r in samples if r['original_ns']>=receipt['injected_ns'] for a in r['authority']);checks['source200ms_never_extended']=all(a['deadline_ns']<=a['source']['earliest_ns']+200_000_000 for r in samples for a in r['authority'] if a['group']==side and a['mode']=='pursuit' and a['source'] is not None)
   if case.startswith('death-'):
    checks['owned_failure_original_fence_observed']=fenced is not None
    if limit is not None and fenced is not None:checks['original_failure_fence_within_selected_bound']=0<=fenced['original_ns']-receipt['injected_ns']<=limit
    if fenced is not None:checks['no_pursuit_after_original_fault_fence']=all(a['mode']!='pursuit' for r in samples if r['original_ns']>=fenced['original_ns'] for a in r['authority'])
 checks['final_Stop_latched']=samples[-1]['flags']['stop_latched'];components['scoped_fault']=section(checks,**details)
 try:components['terminal_cleanup']=cleanup(runtime)
 except (ValueError,KeyError,FileNotFoundError) as e:components['terminal_cleanup']=dict(verdict='Incomplete',error=str(e))
 return dict(schema='minimal-scoped-g1-fault-readback-v1',scenario=case,g1_admission=False,verdict='Pass scoped components' if all(v['verdict'].startswith('Pass') for v in components.values()) else 'Fail or Incomplete',components=components,reader_sha256=sha(__file__),input_sha256={str(p):sha(p) for p in [browser/'browser-result.json',browser/'browser-originals.jsonl.gz',*sorted((runtime/'originals').glob('*.tv2r'))]},remaining=['Full numerical/root/wheel/reference braking and exact source/current clocks/state/native components remain independently required','Five process deaths require a separate fresh owner/session recovery episode, both-clock200ms rest, deliberate freshEnable and full-size motion; this scoped reader never claims those from a death receipt','Worker5/20/100/500ms anddeath matrix requires every declared side/case and peer continuity, no stale result commit and bounded latest-work state'])

def read_recovery(old_runtime,old_browser,runtime,browser,criteria):
 old_runtime=Path(old_runtime);old_browser=Path(old_browser);runtime=Path(runtime);browser=Path(browser)
 old=json.loads((old_runtime/'owned-fault-inventory.json').read_text());new=json.loads((runtime/'owned-fault-inventory.json').read_text());injection=json.loads((old_browser/'injection-receipt.json').read_text());samples,actions,events,inv=originals(runtime);rows=[r for r in read_browser(browser) if r.get('kind')=='browser_snapshot'];markers={m['name']:m for r in rows for m in r.get('markers',[])};enable=inverse_marker(markers['fresh_enable_pressed']);startup=[r for r in samples if r['original_ns']<enable[0]];vmax=criteria.get('rest_body_velocity_rad_s');amax=criteria.get('rest_body_acceleration_rad_s2');tail=[]
 for r in reversed(startup):
  rest=vmax is not None and amax is not None and not r['flags']['operator_enabled'] and not r['flags']['acquired_support_enabled'] and np.max(np.abs(r['body_measured'][1]))<=vmax and np.max(np.abs(r['body_measured'][2]))<=amax and np.all(np.asarray(r['body_measured'][3])==0)
  if not rest:break
  tail.append(r)
 checks=dict(distinct_owned_service_and_owner=old['unit']!=new['unit'] and old['owner']['pid']!=new['owner']['pid'],fresh_disarmed_ready_within10s=0<=new['at_ns']-injection['injected_ns']<=10_000_000_000,explicit_rest_constants=vmax is not None and amax is not None,continuous200ms_disabled_rest_wall_and_sim=len(tail)>=2 and tail[0]['original_ns']-tail[-1]['original_ns']>=200_000_000 and tail[0]['simulation_time_s']-tail[-1]['simulation_time_s']>=.2,deliberate_fresh_Enable=any(r['phase']=='enable' for r in rows) and bool(startup) and all(not r['flags']['operator_enabled'] for r in startup),fresh_both_grabs=any(r['phase']=='moving' and set(r['state']['granted'])=={'left','right'} for r in rows),new_session_epoch=bool(events) and len({r['session_epoch'] for r in events if 'session_epoch' in r})==1 and next(r['session_epoch'] for r in events if 'session_epoch' in r)!=next(r['session_epoch'] for r in originals(old_runtime)[2] if 'session_epoch' in r))
 motion=[r for r in samples if r['flags']['operator_enabled']];checks['both_arms_full_size_measured_motion']=len(motion)>1 and all(np.max(np.ptp(np.asarray([r['body_measured'][0][INDICES[side]] for r in motion]),axis=0))>=.1 for side in ('left','right'))
 # These remain explicit open obligations; fresh-process identity alone proves neither.
 checks['old_packet_replay_rejected_originally']=False;checks['all_root_wheel_and_reference_rest_originally_proved']=False
 return dict(schema='minimal-fresh-owned-recovery-v1',g1_admission=False,**section(checks,terminal_cleanup=cleanup(runtime)),reader_sha256=sha(__file__),remaining=['Replay exact prior-session original packets and retain original rejected ownerACKs','Complete wheel/root/reference200ms rest and original disconnected presentation need their applicable readers'])

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--runtime',type=Path,required=True);p.add_argument('--browser',type=Path,required=True);p.add_argument('--criteria',type=Path);p.add_argument('--previous-runtime',type=Path);p.add_argument('--previous-browser',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 try:r=read_recovery(a.previous_runtime,a.previous_browser,a.runtime,a.browser,json.loads(a.criteria.read_text())) if a.previous_runtime else read(a.runtime,a.browser,json.loads(a.criteria.read_text()) if a.criteria else None)
 except (ValueError,KeyError,IndexError,TypeError,FileNotFoundError) as e:r=dict(verdict='Incomplete',error=str(e),g1_admission=False)
 if a.criteria:r['criteria_sha256']=sha(a.criteria)
 with a.output.open('x') as f:json.dump(r,f,indent=2);f.write('\n')
 print(json.dumps(dict(verdict=r['verdict'],error=r.get('error'))));return int(not r['verdict'].startswith('Pass'))
if __name__=='__main__':raise SystemExit(main())
