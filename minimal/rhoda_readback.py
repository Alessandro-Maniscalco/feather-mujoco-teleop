"""Independent current Rhoda original checks; no G1/hardware admission authority.

Shared original decoding and unchanged motion/media assertions are reused. The
explicit superseded list never becomes Pass. No live owner or browser is started.
"""
from pathlib import Path
import argparse,collections,hashlib,json,os,pickle,sys,time
import numpy as np
V=Path(__file__).resolve().parents[1]
DT=2_000_000
SUPERSEDED=('body_acceleration','body_reference_acceleration','body_tracking','body_joint_reserves','numeric_braking_time_travel_velocity_reserves','numeric_braking_internal_joint_reserves','body_difference_acceleration','body_difference_jerk','body_difference_second_difference_jerk','body_reference_jerk','wheel_reference_acceleration','wheel_acceleration','wheel_difference_acceleration','wheel_difference_jerk','wheel_difference_second_difference_jerk','wheel_reference_jerk','wheel_tracking_velocity','root_linear_acceleration','root_linear_difference_acceleration','root_linear_difference_jerk','root_linear_difference_second_difference_jerk','root_angular_acceleration','root_angular_difference_acceleration','root_angular_difference_jerk','root_angular_difference_second_difference_jerk','left_Stop_brake_time_travel100ms_rest','right_Stop_brake_time_travel100ms_rest','head_Stop_brake_time_travel100ms_rest','torso_Stop_brake_time_travel100ms_rest','steering_Stop_brake_time_travel100ms_rest','wheel_Stop_brake_time_travel100ms_rest','root_Stop_brake_time_travel100ms_rest','root_Stop_angular_travel','release_brakes_and_confirms100ms_rest','base_neutral_measured_braking','torso_neutral_measured_braking')

LAG_SUPERSEDED=('left_every_commit_exact_original_lag80ms','right_every_commit_exact_original_lag80ms')
SUPERSEDED+=LAG_SUPERSEDED

def original_commit_checks(samples,goals,*,input_lifetime_ns=200_000_000):
 """Bind each new arm reference to its admitted original, without a lag certificate."""
 checks={};details={}
 for side in ('left','right'):
  admitted=goals[side];by_source={g['source_original_ns']:g for g in admitted};receipts=np.array([g['received_ns']for g in admitted]);last=None;valid=[];lags=[]
  for row in samples:
   authority=next(a for a in row['authority']if a['group']==side);source=authority['source']
   if authority['mode']!='pursuit'or source is None or row['operation']['phase']=='parking'or source['original_ns']==last:continue
   last=source['original_ns'];exact=by_source.get(last);latest=int(np.searchsorted(receipts,row['original_ns'],side='right'))-1
   okay=exact is not None and latest>=0 and exact['received_ns']<=row['original_ns'] and all(source[k]==exact[k]for k in ('earliest_ns','latest_ns','proof_expires_ns')) and last<=admitted[latest]['source_original_ns']
   valid.append(okay)
   if okay:
    delta=admitted[latest]['source_original_ns']-last;lags.append((delta*1_000_000+999_899)//999_900)
  checks[side+'_every_new_reference_exact_admitted_original']=bool(valid and all(valid));details[side]=dict(new_references=len(valid),maximum_observed_newest_input_lag_ns=max(lags)if lags else None,lag_limit=None,**{('original200ms_interval_gate' if input_lifetime_ns==200_000_000 else 'original_interval_gate'):'every_authorized_interval_original'+str(input_lifetime_ns//1_000_000)+'ms'})
 return checks,details

def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  while b:=f.read(1024*1024):h.update(b)
 return h.hexdigest()
def need(v,m):
 if not v:raise ValueError(m)
def load_originals(directory,*,latency_profile_name="local-v1"):
 from teleop_v2.latency_profile import latency_profile
 profile=latency_profile(latency_profile_name)
 from teleop_v2.stream_recording import read_records
 from teleop_v2.body_physics_record import SCHEMA,WAN_SCHEMA,decode
 wanted=SCHEMA if profile.name=="local-v1" else WAN_SCHEMA
 streams={};samples=[];actions=[];events=[];boundaries=[];cycles=[];count=0
 for serial,sid,raw in read_records(Path(directory)/'originals'):
  count+=1;need(serial==count,'original_serial_gap')
  if sid==0:
   d=pickle.loads(raw);need(d['stream'] not in streams,'duplicate_stream');streams[d['stream']]=d;continue
  need(sid in streams,'unregistered_stream');d=streams[sid]
  encoding=d['metadata'].get('encoding')
  if encoding in (SCHEMA,WAN_SCHEMA):
   need(encoding==wanted,'recorded_physics_latency_schema_mismatch')
   if encoding==WAN_SCHEMA:need(d['metadata'].get('latency_profile')==profile.name and d['metadata'].get('input_lifetime_ns')==profile.input_ns,'recorded_physics_latency_policy_mismatch')
   samples.append(decode(raw,schema=wanted,latency_profile_name=profile.name))
  elif d['name']=='browser-actions':actions.append(pickle.loads(raw))
  elif d['name']=='runtime-events':events.append(pickle.loads(raw))
  elif d['name']=='minimal-cycle-complete':cycles.append(pickle.loads(raw))
  elif d['name']=='minimal-interval-boundaries':need(len(raw)==40,'boundary_size');boundaries.append(np.frombuffer(raw,dtype='<i8').copy())
 producer=json.loads((Path(directory)/'originals/producer-result.json').read_text());writer=json.loads((Path(directory)/'originals/writer-result.json').read_text())
 need(producer['dropped']==0 and producer['drained'] is True and writer['error'] is None and producer['offered']==producer['published']==producer['consumed']==producer['written']==writer['records']==writer['last_sequence']==count,'complete_drained_originals')
 need(samples and cycles,'nonempty_physics_and_cycles')
 return samples,actions,events,boundaries,cycles,dict(records=count,physics_steps=len(samples),stream_descriptors=streams)

def startup_identity_checks(samples,owner,ready,bootstrap):
 """Bind original owner timing and physics rows to the one course bootstrap."""
 started=owner['at_ns'];ready_at=ready['original_ns']
 need(type(started)is int and type(ready_at)is int,'integer_original_owner_ready_timestamps_required')
 raw=bootstrap['raw_utf8'];need(type(raw)is str and len(raw.encode('utf8'))<=65536,'bounded_original_bootstrap_required')
 session=json.loads(raw)['bootstrap']['stamp']['session_epoch']
 need(type(session)is str and bool(session) and bool(samples),'nonempty_original_bootstrap_and_physics_session_required')
 observed=[row['session'] for row in samples]
 checks=dict(physics_session_matches_bootstrap=all(type(value)is str and value==session for value in observed))
 detail=dict(owner_start_ns=started,ready_original_ns=ready_at,elapsed_ns=ready_at-started,owner_ready_within20s=0<=ready_at-started<=20_000_000_000,bootstrap_session=session,physics_samples=len(observed),observed_physics_sessions=sorted(set(observed)),scope='One recorded course; owner readiness is not displayed-frame startup; no cross-session recovery or pre-recording identity claim.')
 return checks,detail

def initial_startup_pose_checks(samples,park,tracking_error):
 """First acquired physics sample only; arm/head park comparison from selected profile."""
 need(bool(samples),'initial_startup_sample_required')
 row=samples[0];measured=np.asarray(row['body_measured']);park=np.asarray(park);tolerance=np.asarray(tracking_error)
 need(measured.ndim==2 and measured.shape[0]>=1 and measured.shape[1]>=16 and park.ndim==1 and len(park)>=16 and tolerance.ndim==1 and len(tolerance)>=16,'initial_startup_axis_shape')
 position=measured[0,:16];target=park[:16];limits=tolerance[:16]
 finite=bool(np.isfinite(position).all() and np.isfinite(target).all() and np.isfinite(limits).all() and np.all(limits>=0))
 errors=abs(position-target)
 checks=dict(initial_measured_arms_camera_down=bool(finite and np.all(errors<=limits)),initial_acquired_support_disabled=not row['flags']['acquired_support_enabled'])
 detail=dict(original_ns=row['original_ns'],physics_revision=row['physics_revision'],axis_count=16,measured=position.tolist(),park=target.tolist(),tracking_error_limits=limits.tolist(),maximum_absolute_error=float(np.max(errors)) if finite else None,scope='First acquired original physics sample; 14 arm and 2 head axes; not a continuous startup or geometric certification.')
 return checks,detail

def joint_checks(samples,plant,body,dynamics,observations=None):
 need(bool(samples),'nonempty_joint_samples')
 measured=np.array([r['body_measured'] for r in samples]);reference=np.array([r['body_reference'] for r in samples]);wheel=np.array([r['wheel_measured'] for r in samples]);wr=np.array([r['wheel_reference'] for r in samples]);q=np.array([r['qpos'] for r in samples]);v=np.array([r['qvel'] for r in samples]);force=np.array([r['actuator_force'] for r in samples]);ranges=np.asarray(plant.model.mj.jnt_range)[plant.body_jids];wl=dynamics.wheels
 checks=dict(all_states_finite=all(np.isfinite(x).all() for x in (measured,reference,wheel,wr,q,v,force)),measured_positions_match_raw=bool(np.array_equal(q[:,plant.body_qids],measured[:,0]) and np.array_equal(v[:,plant.body_dofs],measured[:,1])),measured_torque_matches_raw=bool(np.array_equal(force[:,plant.body_actuators],measured[:,3]) and np.array_equal(force[:,plant.wheel_actuators],wheel[:,3])),body_joint_position=bool(np.all(measured[:,0]>=ranges[:,0]) and np.all(measured[:,0]<=ranges[:,1])),reference_operational_joint_position=bool(np.all(reference[:,0]>=body.lower) and np.all(reference[:,0]<=body.upper)),body_velocity=bool(np.all(abs(measured[:,1])<=body.array('velocity')+1e-8)),body_effort=bool(np.all(abs(measured[:,3])<=body.array('effort')+1e-8)),body_reference_velocity=bool(np.all(abs(reference[:,1])<=body.reference_velocity+1e-9)),wheel_velocity=bool(np.all(abs(wheel[:,1])<=wl.velocity_rad_s+1e-8)),wheel_reference_velocity=bool(np.all(abs(wr[:,1])<=wl.reference_velocity_rad_s+1e-9)),wheel_effort=bool(np.all(abs(wheel[:,3])<=wl.effort_nm+1e-8)))
 for label,sl,cap in (('root_linear_velocity',slice(0,3),dynamics.root.linear_velocity_m_s),('root_angular_velocity',slice(3,6),dynamics.root.angular_velocity_rad_s)):checks[label]=bool(np.all(np.linalg.norm(v[:,sl],axis=1)<=cap))
 checks['wheel_velocity_matches_raw']=bool(np.array_equal(v[:,plant.wheel_dofs],wheel[:,1]))
 if observations is not None:
  excess=abs(reference[:,1])-body.reference_velocity;where=np.argwhere(excess>0)
  observations.update(measured_position_ranges=ranges.tolist(),reference_operational_lower=body.lower.tolist(),reference_operational_upper=body.upper.tolist(),measured_velocity_caps=body.array('velocity').tolist(),measured_effort_caps=body.array('effort').tolist(),reference_velocity_caps=body.reference_velocity.tolist(),maximum_reference_velocity_excess=float(np.max(excess)),reference_velocity_violations=[dict(physics_revision=samples[int(i)]['physics_revision'],axis=int(j),actual=float(reference[i,1,j]),limit=float(body.reference_velocity[j])) for i,j in where[:32]],comparison='Root-selected roundoff only: reference velocity1e-9, measured velocity/torque1e-8; exact excess is always reported',reference_velocity_tolerance=1e-9,measured_velocity_torque_tolerance=1e-8)
 off=np.array([not r['flags']['acquired_support_enabled'] for r in samples]);checks['every_acquired_motor_off_force_exactly_zero']=bool(off.any() and np.all(force[off]==0))
 return checks

def interval_checks(samples,boundaries,events,expected_model=None,expected_configuration=None,*,input_lifetime_ns=200_000_000):
 table={r['physics_revision']:r for r in samples};valid=[];fresh=[];failures=[];byrev={};checks={}
 for raw in boundaries:
  prior,prior_ns,fence,revision,acquired=map(int,raw);row=table.get(revision);okay=row is not None and revision==prior+1 and acquired==row['original_ns'] and prior_ns<=fence<=acquired and (prior not in table or prior_ns==table[prior]['original_ns']) and (not row['flags']['owner_support_enabled'] or fence+DT-prior_ns<250_000_000);valid.append(okay);byrev[revision]=(prior,prior_ns,fence)
  if not okay:continue
  for a in row['authority']:
   if a['mode']!='pursuit' or row['operation']['phase']=='parking':continue
   src=a['source'];good=src is not None and src['latest_ns']<=fence and a['deadline_ns']<=src['earliest_ns']+input_lifetime_ns and fence+DT<src['earliest_ns']+input_lifetime_ns and fence+DT<min(src['proof_expires_ns'],a['deadline_ns']) and fence-prior_ns<250_000_000
   fresh.append(good)
   if not good and len(failures)<64:failures.append(dict(revision=revision,group=a['group'],fence_ns=fence,authority=a))
 checks['every_original_interval_has_exact_boundary']=len(boundaries)==len(samples) and len(byrev)==len(samples)
 checks['all_original_boundaries_and_feedback250ms']=bool(valid and all(valid));checks['every_authorized_interval_original'+str(input_lifetime_ns//1_000_000)+'ms']=bool(fresh and all(fresh))
 collisions=[e for e in events if e.get('kind')=='minimal_collision_sample'];collision_by_revision={e['revision']:e for e in collisions};seen=set()
 gates=[e.get('event',e) for e in events if e.get('event',e).get('kind')=='collision_gate']
 supported=[r for r in samples if r['flags']['owner_support_enabled']]
 seen={r['owner_cycle_index'] for r in supported}
 async_detail=None
 if gates:
  bound,async_detail=async_collision_checks(samples,byrev,gates,expected_model,expected_configuration)
 else:
  # No monitor gate can substantiate an asynchronous pursuit interval. Hold
  # needs no clear coverage; an ordinary synchronous sample does.
  monitor=any('monitor' in e or 'coverage' in e for e in collisions);bound=[];cycle_sample={}
  for r in supported:
   cycle=r['owner_cycle_index']
   if cycle in cycle_sample:continue
   before=byrev.get(r['physics_revision']);e=None if before is None else collision_by_revision.get(before[0])
   cycle_sample[cycle]=(e,before)
  for r in samples:
   if not any(a['mode']=='pursuit' for a in r['authority']):continue
   e,first=cycle_sample.get(r['owner_cycle_index'],(None,None));boundary=byrev.get(r['physics_revision'])
   good=bool(not monitor and e is not None and first is not None and boundary is not None and
    e.get('sample_ns')==first[1] and e.get('sample_ns')<=e.get('checked_ns',-1)<=first[2] and
    e.get('result',{}).get('accepted') is True and e.get('result',{}).get('reason')=='clear' and e.get('result',{}).get('snapshot')=='measured' and
    0<=boundary[2]+DT-e['sample_ns']<120_000_000)
   bound.append(good)
  async_detail=dict(policy='no_gate_originals',monitor_samples_present=monitor,ordinary_pursuit_intervals=len(bound),coverage_applicable=bool(bound),missing_monitor_gate_for_pursuit=bool(monitor and bound))
 checks['periodic_collision_original_sample_binding']=False if not seen or any(x is False for x in bound) else None if any(x is None for x in bound) else True
 return checks,dict(boundaries=len(boundaries),collision_samples=len(collisions),supported_cycles=len(seen),freshness_failures=failures,async_collision=async_detail)


def async_collision_checks(samples,boundaries,gates,expected_model=None,expected_configuration=None):
 table={r['physics_revision']:r for r in samples};byrev={};validated=[];ages=[];limits=set()
 for gate in gates:
  limit=gate['monitor'].get('max_coverage_age_ns',80_000_000)
  need(type(limit)is int and 0<limit<=120_000_000,'bounded_original_collision_coverage_age')
  limits.add(limit)
  first,last=gate['first_revision'],gate['final_revision']
  need(type(first)is int and type(last)is int and 0<=last-first<=20,'bounded_native_collision_gate')
  for revision in range(first+1,last+1):
   need(revision not in byrev,'overlapping_native_collision_gates');byrev[revision]=gate
 for row in samples:
  if not any(a['mode']=='pursuit' for a in row['authority']):continue
  gate=byrev.get(row['physics_revision']);boundary=boundaries.get(row['physics_revision']);okay=False
  if gate is not None and boundary is not None:
   fence=boundary[2]
   if gate.get('collision_recovery') is True:
    # This only binds the recorded owner's held-Y deadline, not an independent
    # proof of gesture admission, focus/tracking or full recovery qualification.
    source=gate.get('recovery_y_source');fields=('earliest_ns','latest_ns','proof_expires_ns')
    if type(source)is dict and all(type(source.get(k)) is int for k in fields):
     deadline=min(source['earliest_ns']+200_000_000,source['proof_expires_ns'])
     okay=bool(source['earliest_ns']<=source['latest_ns']<=gate['original_ns']<=fence and
      gate['coverage_deadline_ns']==deadline and fence+DT<deadline and
      type(source.get('clock_epoch'))is str and bool(source['clock_epoch']))
    # A producer assertion plus time is not an independent Y-edge/grab join.
    # Keep plausible recovery explicitly incomplete, never an ordinary Pass.
    validated.append(None if okay else False);continue
   monitor=gate['monitor'];coverage=gate['coverage'];checked=monitor.get('latest_checked')
   if checked is not None:
    snapshot=checked['snapshot'];original=table.get(snapshot['revision'])
    limit=monitor.get('max_coverage_age_ns',80_000_000);deadline=snapshot['sample_ns']+limit
    identity=checked['identity'];age=fence+DT-snapshot['sample_ns'];ages.append(age)
    okay=bool(original is not None and original['original_ns']==snapshot['sample_ns'] and
      np.isfinite(original['qpos']).all() and hashlib.sha256(np.asarray(original['qpos'],dtype='<f8').tobytes()).hexdigest()==snapshot['qpos_sha256'] and
      original['physics_revision']<=boundary[0] and snapshot['sample_ns']<=checked['started_ns']<=checked['finished_ns']<=checked['received_ns']<=gate['original_ns']<=fence and
      identity.split(':')[0]==monitor['monitor_epoch'] and monitor['first_failure']is None and monitor['latched_reason']is None and
      checked['result']['accepted']is True and checked['result'].get('reason')=='clear' and checked['result']['snapshot']=='measured' and
      coverage['hold']is False and coverage.get('result')==checked['result'] and coverage['sample_ns']==snapshot['sample_ns'] and coverage['revision']==snapshot['revision'] and
      gate['coverage_deadline_ns']==coverage['coverage_deadline_ns']==checked['coverage_deadline_ns']==deadline and 0<=age<limit and
      (expected_model is None or monitor['model_identity']==expected_model) and
      (expected_configuration is None or monitor['configuration_identity']==expected_configuration))
  validated.append(okay)
 return validated,dict(policy='latest_measured_original_declared_age',coverage_age_ceiling_ns=120_000_000,
      declared_coverage_ages_ns=sorted(limits),historical_absent_declaration_ns=80_000_000,
      native_blocks=len(gates),pursuit_intervals=len(validated),unjoined_recovery_intervals=sum(x is None for x in validated),
     max_original_horizon_age_ns=max(ages)if ages else None,collision_free_guarantee=False)

def rest_observation(samples,begin_ns,indices,reference_indices=None):
 # Confirmation is measured in both clocks, with no stopping deadline/travel cap.
 first=None;start=None;travel=0.;initial=None
 for row in samples:
  if row['original_ns']<begin_ns:continue
  body=row['body_measured'];reference=row['body_reference'];pos=np.asarray(body[0,indices]);initial=pos.copy() if initial is None else initial;travel=max(travel,float(np.max(abs(pos-initial))))
  quiet=np.max(abs(body[1,indices]))<=.002 and np.max(abs(body[2,indices]))<=.20 and (reference_indices is None or np.max(abs(reference[1:3,reference_indices]))<=1e-9)
  if not quiet:start=None;continue
  if start is None:start=(row['original_ns'],row['simulation_time_s'])
  if row['original_ns']-start[0]>=100_000_000 and row['simulation_time_s']-start[1]>=.1-1e-10:first=row['original_ns'];break
 return dict(continuous100ms_rest_observed=first is not None,confirmation_ns=first,response_ns=None if first is None else first-begin_ns,observed_travel=travel,guaranteed_time_or_distance=False)

def lifecycle_current(old,samples,actions,browser,markers,plant,body,dynamics,relative):
 checks,detail=old(samples,actions,browser,markers,plant,body,dynamics,relative)
 for name in SUPERSEDED:checks.pop(name,None)
 from qualify_record import inverse_marker
 release=inverse_marker(markers['release'])[0];detail['release_observation']=rest_observation(samples,release,slice(0,14),slice(0,14));checks['release_measured100ms_rest_before_park']=detail['release_observation']['continuous100ms_rest_observed'] and ('park' not in detail or detail['release_observation']['confirmation_ns']<=detail['park']['admitted_ns'])
 if 'Stop' in detail:
  detail['Stop']['legacy_tuning_window_observations_only']=detail['Stop'].pop('groups',{})
  detail['Stop']['observed_rest_without_certified_bounds']={name:rest_observation(samples,detail['Stop']['dispatch_started_ns'],sl,sl) for name,sl in (('left',slice(0,7)),('right',slice(7,14)),('head',slice(14,16)),('torso',slice(16,17)),('steering',slice(17,20)))}
 return checks,detail

def timing_checks(samples,cycles,close,profile=None):
 from timing_record import audit_pacing
 from teleop_v2.timing_policy import timing_limits
 limits=timing_limits(profile) if profile is not None else dict(work_ns=65_000_000,p99_ns=50_000_000,start_gap_ns=65_000_000)
 pacing=audit_pacing(cycles,close['final_pacing_tail'],profile);table={r['physics_revision']:r for r in samples};supported=[];passive=[];binding=[]
 for i,c in enumerate(cycles):
  rs=[table.get(j) for j in range(c['first_revision']+1,c['final_revision']+1)];valid=len(rs)==20 and all(r is not None for r in rs) and rs[-1]['original_ns']==c['final_sample_ns'] and rs[-1]['simulation_time_ns']==round(c['simulation_s']*1e9);binding.append(valid)
  if not valid:continue
  is_passive=all(not any(r['flags'][k] for k in ('acquired_support_enabled','owner_support_enabled','operator_enabled','stop_latched')) and np.all(r['actuator_force']==0) and np.all(abs(r['qvel'])<=.002) and np.all(abs(r['qacc'])<=.20) and all(a['mode']=='hold' for a in r['authority']) for r in rs)
  tail=cycles[i+1]['previous_wait'] if i+1<len(cycles) else close['final_pacing_tail'];row=(tail['observed_ns']-c['loop_started_ns'],c['loop_start_gap_ns']);(passive if is_passive else supported).append(row)
 checks=dict(complete_cycle_final_step_binding=bool(binding and all(binding) and len(cycles)==close['cycles']+len(close.get('shutdown_cycles',[]))),integer_CPU90pct_5ms_no_catchup=pacing['original_integer_accounting'] is True)
 details={}
 for name,rows in (('supported',supported),('proved_passive',passive)):
  if not rows:continue
  work=np.array([r[0] for r in rows]);gaps=[r[1] for r in rows if r[1] is not None];ceiling=limits['work_ns'] if name=='supported' else 100_000_000;gap_ceiling=limits['start_gap_ns'] if name=='supported' else 100_000_000
  checks[name+'_work_p99']=bool(np.quantile(work,.99)<=limits['p99_ns'] if name=='supported' else max(work)<=ceiling);checks[name+'_work_max']=bool(max(work)<=ceiling);checks[name+'_start_max']=bool(gaps and max(gaps)<=gap_ceiling)
  details[name]=dict(cycles=len(rows),work_p99_ns=float(np.quantile(work,.99)),work_max_ns=int(max(work)),start_max_ns=max(gaps) if gaps else None)
 return checks,dict(scopes=details,pacing=pacing,limits=limits)

def target_observations(samples,events,expected=(),*,input_lifetime_ns=200_000_000):
 rows=[]
 for record in events:
  event=record.get('event',record)
  if event.get('kind') in ('target_rejected','target_rejection'):
   side=event.get('side',event.get('channel'));stamp=event.get('now_ns',event.get('original_ns',record.get('original_ns')));after=[] if stamp is None else [r for r in samples if r['original_ns']>=stamp]
   detail=event.get('detail',{});required=('kind','side','reason','now_ns','physics_revision','sample_ns','source','stamp','detail');schema=all(k in event for k in required) and side in ('left','right') and type(event.get('physics_revision')) is int and type(event.get('sample_ns')) is int and event['sample_ns']<=event['now_ns'] and isinstance(event['source'],dict) and isinstance(event['stamp'],dict)
   sample=next((r for r in samples if r.get('physics_revision')==event.get('physics_revision')),None);src=event.get('source',{});schema=schema and sample is not None and sample['original_ns']==event['sample_ns'] and all(type(src.get(k)) is int for k in ('original_ns','earliest_ns','latest_ns','proof_expires_ns')) and src.get('original_ns')==detail.get('source_original_ns')
   thresholds=all(detail.get(k)==v for k,v in {'channel':side,'position_limit_m':.2,'orientation_limit_rad':1.5,'velocity_limit_m_s':2.,'source_clock_rate_bound_ppm':100}.items())
   reason=event.get('reason');observed={'target_pose_jump':('position_delta_m',.2),'target_orientation_jump':('orientation_delta_rad',1.5),'target_linear_velocity':('linear_velocity_m_s',2.)};proved=False
   if reason in observed:
    key,limit=observed[reason];value=detail.get(key);proved=type(value) in (int,float) and np.isfinite(value) and value>limit
   elif reason=='target_source_stale' and schema:
    src=event['source'];proved=all(type(src.get(k)) is int for k in ('earliest_ns','proof_expires_ns')) and (event['now_ns']-src['earliest_ns']>=input_lifetime_ns or event['now_ns']>=src['proof_expires_ns'])
   ended=bool(schema and after and side in ('left','right') and all(next(a for a in r['authority'] if a['group']==side)['mode']!='pursuit' for r in after[:1]))
   rows.append(dict(event=event,side=side,local_Hold_observed=ended,exact_schema=schema,thresholds_declared=thresholds,rejection_condition_independently_proved=bool(proved)))
 checks={}
 for item in expected:
  side,reason=item.split(':',1);match=[r for r in rows if r['side']==side and r['event'].get('reason')==reason];checks['target_rejection_'+side+'_'+reason]=bool(match and all(r['local_Hold_observed'] and r['exact_schema'] and r['thresholds_declared'] and r['rejection_condition_independently_proved'] for r in match))
 return checks,dict(status='Incomplete: target-rejection cases unexercised' if not rows else 'Observed; per-case predicates remain explicit',rows=rows,wire_boundary='Malformed pre-admission/nonfinite bytes are discarded and cannot grant or renew authority; a prior valid reference retains its original expiry. No immediate scoped Hold is claimed.',thresholds={'position_m':.2,'orientation_rad':1.5,'linear_velocity_m_s':2.,'clock_rate_ppm':100},unproved_reasons='Nonfinite/orientation/clock/replay/order rejection predicates need their original attempted target/source histories or matching focused controls; event reason alone never passes them')

def collision_response(samples,events,plant=None,expect=False,inter_arm=False):
 observations=[]
 for e in events:
  if e.get('kind')!='minimal_collision_sample' or e.get('result',{}).get('accepted') is not False:continue
  result=e['result'];stamp=e['checked_ns'];before=[r for r in samples if r['original_ns']<=stamp];after=[r for r in samples if r['original_ns']>=stamp];pair=result.get('pair');owners=[]
  if plant is not None and pair is not None:
   m=plant.model.mj;left=set(map(int,m.jnt_bodyid[plant.body_jids[:7]]));right=set(map(int,m.jnt_bodyid[plant.body_jids[7:14]]))
   for geom in pair:
    body=int(m.geom_bodyid[geom]);owner='environment'
    while body:
     if body in left:owner='left';break
     if body in right:owner='right';break
     body=int(m.body_parentid[body])
    owners.append(owner)
  measured=result.get('snapshot')=='measured' and result.get('reason')=='collision_threshold' and pair is not None and type(result.get('margin_m')) in (int,float) and result['margin_m']<0
  ended=bool(after and all(a['mode']!='pursuit' for a in after[0]['authority']) and after[0]['flags']['owner_support_enabled'])
  speed=lambda r:float(np.linalg.norm(np.r_[r['body_measured'][1],r['wheel_measured'][1]]))
  initial=None if not before else speed(before[-1]);decelerated=bool(initial is not None and initial>0 and after and min(speed(r) for r in after)<initial)
  observations.append(dict(physics_revision=e['revision'],checked_ns=stamp,reason=result.get('reason'),snapshot=result.get('snapshot'),pair=pair,pair_owners=owners,measured_hazard=measured,local_supported_SoftStop=ended,deceleration_observed=decelerated,response_time_or_distance_guaranteed=False))
 checks={}
 if expect:checks['measured_collision_local_supported_SoftStop']=bool(observations and any(x['measured_hazard'] and x['local_supported_SoftStop'] and x['deceleration_observed'] for x in observations))
 if inter_arm:checks['inter_arm_measured_collision_SoftStop']=bool(observations and any(set(x['pair_owners'])=={'left','right'} and x['measured_hazard'] and x['local_supported_SoftStop'] and x['deceleration_observed'] for x in observations))
 return checks,observations

def current_course_checks(normal_checks):
 # Source/course/configuration identity remains a binding check in this reader.
 return {k:v for k,v in normal_checks.items() if k not in SUPERSEDED}

def continuity_fraction_for(latency_profile_name):
 from teleop_v2.latency_profile import latency_profile
 return {'local-v1':.03,'wan-mujoco-v1':.15,'wan-mujoco-v2':.20}[latency_profile(latency_profile_name).name]

def read(directory,candidate,course_path,browser_directory,*,historical=False,probe=False,expected=(),expect_collision=False,expect_inter_arm=False,latency_profile_name="local-v1"):
 start=time.monotonic();directory=Path(directory);candidate=Path(candidate).resolve();sys.path[:0]=[str(candidate/'src'),str(candidate/'tools'),str(Path(__file__).parent)]
 from teleop_v2.latency_profile import latency_profile
 timing=latency_profile(latency_profile_name)
 import qualify_record as normal
 from runtime import configuration
 files=sorted((directory/'originals').glob('*.tv2r'))+[directory/'originals/producer-result.json',directory/'originals/writer-result.json',directory/'preview-result.json',directory/'qualification-manifest.json']
 if not probe:files += [Path(browser_directory)/'browser-originals.jsonl.gz',Path(browser_directory)/'browser-result.json',Path(course_path),directory/'ready.json',directory/'owner-start.json',directory.parent/'bootstrap-original.json']
 if not probe:files += [directory.parent/('runner-result.json' if historical else 'owner-launch.json'),directory.parent/'source-before.json',directory/'service-command.json',directory/'journal-archive/manifest.json',*sorted((directory/'journal-archive').glob('*.tv2j*'))]
 before={str(p):(p.stat().st_size,p.stat().st_mtime_ns) for p in files};samples,actions,events,boundaries,cycles,inventory=load_originals(directory,latency_profile_name=latency_profile_name);close=json.loads((directory/'preview-result.json').read_text());manifest=json.loads((directory/'qualification-manifest.json').read_text());need(manifest.get('latency_profile','local-v1')==latency_profile_name,'manifest_latency_profile_mismatch');checks={};details={};joint_detail={};joint_context={}
 if probe:
  cfg=configuration(candidate,latency_profile_name=latency_profile_name);_,body,dynamics,_=cfg.load();plant=cfg.plant();checks.update(joint_checks(samples,plant,body,dynamics,observations=joint_detail));ic,details['intervals']=interval_checks(samples,boundaries,events,manifest['model_identity'],manifest['configuration_identity'],input_lifetime_ns=timing.input_ns);checks.update(ic)
 else:
  saved=(normal.originals,normal.numeric_checks,normal.interval_collision_checks,normal.lifecycle_checks)
  normal.originals=lambda d:(samples,actions,events,dict(inventory,_boundaries=boundaries)) if Path(d).resolve()==directory.resolve() else (_ for _ in ()).throw(ValueError('exact_cached_original_directory'))
  def current_numeric(rows,plant,body,dynamics,**kwargs):
   joint_context['plant']=plant;joint_context['body']=body;return joint_checks(rows,plant,body,dynamics,observations=joint_detail)
  normal.numeric_checks=current_numeric;normal.interval_collision_checks=lambda rows,bs,es,**kwargs:interval_checks(rows,bs,es,manifest['model_identity'],manifest['configuration_identity'],input_lifetime_ns=timing.input_ns);normal.lifecycle_checks=lambda *args:lifecycle_current(saved[3],*args)
  try:result,_=normal.analyze(directory,candidate,course_path,browser_directory,continuity_fraction=continuity_fraction_for(latency_profile_name),latency_profile_name=latency_profile_name)
  finally:normal.originals,normal.numeric_checks,normal.interval_collision_checks,normal.lifecycle_checks=saved
  checks.update(current_course_checks(result['checks']));commits,details['original_commit_binding']=original_commit_checks(samples,normal.admitted_goals(actions),input_lifetime_ns=timing.input_ns);checks.update(commits);details.update({k:result[k] for k in ('arms','mapping','signed_axes','witness','media','lifecycle','interval_collision')});details['original_helper_source_match']=result['checks']['exact_source_binding']
  startup,details['initial_startup_pose']=initial_startup_pose_checks(samples,joint_context['plant'].park_position,joint_context['body'].tracking_error);checks.update(startup)
  startup_identity,details['startup_identity']=startup_identity_checks(samples,json.loads((directory/'owner-start.json').read_text()),json.loads((directory/'ready.json').read_text()),json.loads((directory.parent/'bootstrap-original.json').read_text()));checks.update(startup_identity)
  from startup_display import read_course as read_display_startup
  details['display_startup']=read_display_startup(directory.parent,historical=historical,latency_profile_name=latency_profile_name);checks['display_startup_within20s']=details['display_startup']['upper_at_most_20s']
 t=np.array([r['original_ns'] for r in samples]);sim=np.array([r['simulation_time_ns'] for r in samples]);rev=np.array([r['physics_revision'] for r in samples]);checks['all_original_physics_advances']=bool(np.all(np.diff(t)>0) and np.all(np.diff(sim)==DT) and np.all(np.diff(rev)==1))
 details['joint_constraints']=joint_detail
 tc,details['timing']=timing_checks(samples,cycles,close,configuration(candidate).load()[0].raw);checks.update(tc);target,details['target_rejections']=target_observations(samples,events,expected,input_lifetime_ns=timing.input_ns);checks.update(target)
 collision,details['collision_response']=collision_response(samples,events,plant if probe else joint_context.get('plant'),expect=expect_collision,inter_arm=expect_inter_arm);checks.update(collision)
 checks['owned_close_rest_cleanup']=close.get('rest_at_close') is True and close.get('cleanup_errors')==[]
 if probe:
  records=close.get('minimal_records',close.get('qualification_records'))
  checks['complete_original_owner_evidence_receipts']=bool(type(records)is dict and records.get('complete') is True and records.get('event_loss') is False and records.get('event_drops')==0 and close.get('evidence_incomplete') is False)
 descriptor=[s for s in inventory['stream_descriptors'].values() if s['metadata'].get('encoding')==('complete-body-physics-fixed-layout-wan-v1' if latency_profile_name!='local-v1' else 'complete-body-physics-fixed-layout-v1')];policy=bool(descriptor and all(s['metadata'].get('motion_policy')==configuration(candidate).motion_policy for s in descriptor));source_exact=bool(manifest['source_files_sha256']) and all(Path(p).is_file() and sha(p)==h for p,h in manifest['source_files_sha256'].items())
 guard_pinned=any(p.endswith('/minimal/rhoda_guard.py') for p in manifest['source_files_sha256']);target_pinned=any(p.endswith('/src/teleop_v2/target_rejection.py') for p in manifest['source_files_sha256'])
 if not historical:checks['current_source_binding']=source_exact;checks['current_Rhoda_guard_policy']=policy;checks['current_guard_and_target_sources_pinned']=guard_pinned and target_pinned
 need(all(before[str(p)]==(p.stat().st_size,p.stat().st_mtime_ns) for p in files),'original_inputs_changed');failed=[k for k,v in checks.items() if v is not None and not bool(v)];incomplete=[k for k,v in checks.items() if v is None]
 # Component classification is explicit and never an aggregate substitution.
 safety={k:v for k,v in checks.items() if k in ('all_states_finite','measured_positions_match_raw','measured_torque_matches_raw','body_joint_position','reference_operational_joint_position','body_velocity','body_effort','body_reference_velocity','wheel_velocity','wheel_reference_velocity','wheel_effort','wheel_velocity_matches_raw','every_authorized_interval_original'+str(timing.input_ns//1_000_000)+'ms','all_original_boundaries_and_feedback250ms','periodic_collision_original_sample_binding','every_acquired_motor_off_force_exactly_zero')}
 timing={k:v for k,v in checks.items() if k in tc};operator={k:v for k,v in checks.items() if k not in safety and k not in timing and not k.startswith(('current_','target_rejection_')) and k not in collision}
 from qualify_record import check_status
 component=lambda values:dict(status=check_status(values),checks=values)
 components=dict(current_scoped_motion_safety=component(safety),unaffected_operator_motion_media=component(operator),timing_CPU=component(timing),target_rejection_controls=component(target),collision_fault_controls=dict(component(collision),reason='Measured snapshots only; positive actual SoftStop and inter-arm cases are explicit expected probes, no next-reference certificate.'),source_applicability=dict(status='Historical artifact, current source not claimed' if historical else 'Pass' if source_exact and policy and guard_pinned and target_pinned else 'Incomplete',current_source_exact=source_exact,current_guard_policy_recorded=policy))
 report=dict(schema='rhoda-current-original-readback-v1',components=components,verdict='Fail current scoped checks' if failed else 'Incomplete current scoped checks' if incomplete else 'Historical observations only' if historical else 'Pass current scoped checks',g1_admission=False,historical_artifact=historical,checks={k:None if v is None else bool(v) for k,v in checks.items()},failed=failed,incomplete=incomplete,superseded={k:dict(status='Superseded',reason=('Separate newest-input lag certificate superseded prospectively; original200ms expiry and exact admitted-source binding remain.' if k in LAG_SUPERSEDED else 'User-selected Rhoda scope removes certification/derivative/tracking or guaranteed stopping-time/travel predicate; old reports remain unchanged.')) for k in SUPERSEDED},provenance=dict(current_source_exact=source_exact,current_guard_policy_recorded=policy,manifest_sha256=sha(directory/'qualification-manifest.json'),configuration_identity=manifest['configuration_identity'],model_identity=manifest['model_identity'],reader_sha256=sha(__file__),reused_normal_reader_sha256=sha(Path(normal.__file__)),contract_sha256=sha(Path(os.environ.get('TELEOP_REQUIREMENTS_PATH',str(V/'REQUIREMENTS_and_SPECS.md'))))),details=details,original_inputs={str(p):sha(p) for p in files},inventory={k:v for k,v in inventory.items() if k!='stream_descriptors'},elapsed_wall_s=time.monotonic()-start,remaining=['Current source-bound bad-target/joint-constraint/collision Hold/SoftStop probes as applicable','Complete selected pair/exclusion and target threshold declaration','Other applicable authority/loss/recovery/startup/diagnostic and S08 publication-interval originals; no248-bundle gate reinstated','Actual QuestG2, declared-routeG3 and originalG4 criteria remain separate'])
 return report

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);p.add_argument('--candidate',type=Path,required=True);p.add_argument('--course',type=Path);p.add_argument('--browser',type=Path);p.add_argument('--output',type=Path,required=True);p.add_argument('--latency-profile',choices=('local-v1','wan-mujoco-v1','wan-mujoco-v2'),default='local-v1');p.add_argument('--historical',action='store_true');p.add_argument('--probe',action='store_true');p.add_argument('--expect-rejection',action='append',default=[]);p.add_argument('--expect-collision',action='store_true');p.add_argument('--expect-inter-arm-collision',action='store_true');a=p.parse_args();need(a.probe or a.course is not None and a.browser is not None,'course_browser_required_for_normal')
 try:r=read(a.directory,a.candidate,a.course,a.browser,historical=a.historical,probe=a.probe,expected=a.expect_rejection,expect_collision=a.expect_collision,expect_inter_arm=a.expect_inter_arm_collision,latency_profile_name=a.latency_profile)
 except Exception as e:r=dict(schema='rhoda-current-original-readback-v1',verdict='Incomplete',error=type(e).__name__+': '+str(e),g1_admission=False)
 with a.output.open('x') as f:json.dump(r,f,indent=2);f.write('\n')
 print(json.dumps({k:r.get(k) for k in ('verdict','failed','error','elapsed_wall_s')}));return int(r['verdict']!='Pass current scoped checks')
if __name__=='__main__':raise SystemExit(main())
