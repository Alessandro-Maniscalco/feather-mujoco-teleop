"""Independent current normal-course components from immutable original records.

No certificate/region equivalence, G1 admission, optical, Quest or hardware claim.
Missing evidence is Incomplete; no generated timestamp or midpoint substitutes.
"""
from pathlib import Path
import argparse, gzip, hashlib, json, math, pickle, sys
import numpy as np

SIDES=('left','right')
DT=.002


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def endpoint_fit(times,points,goals):
    """Fit each uncertain endpoint separately; never clock midpoints."""
    times=np.asarray(times,dtype=np.int64);points=np.asarray(points,dtype=float)
    origin=int(min(times[0],goals[0]['earliest_ns']))
    measured_t=(times-origin).astype(float)/1e9
    wanted=np.array([g['position'] for g in goals]);out={}
    for endpoint in ('earliest_ns','latest_ns'):
        source=(np.array([g[endpoint] for g in goals],dtype=np.int64)-origin)/1e9
        best=None
        for delay_ns in range(0,501_000_000,1_000_000):
            sample=source+delay_ns/1e9
            if sample[0]<measured_t[0] or sample[-1]>measured_t[-1]:continue
            predicted=np.column_stack([np.interp(sample,measured_t,points[:,k]) for k in range(3)])
            error=np.linalg.norm(predicted-wanted,axis=1);rms=float(np.sqrt(np.mean(error**2)))
            if best is None or rms<best['rms_m']:best=dict(delay_ns=delay_ns,rms_m=rms,maximum_m=float(max(error)))
        out[endpoint]=best
    return out


def continuous_window(times,simulation,good,required_s,deadline_ns=None):
    start=None
    for i,okay in enumerate(good):
        if deadline_ns is not None and times[i]>deadline_ns:break
        if not okay:start=None;continue
        if start is None:start=i
        if times[i]-times[start]>=round(required_s*1e9) and simulation[i]-simulation[start]>=required_s-1e-10:return start,i
    return None


def demand_curve(course,side):
    t=np.array([r['time_s'] for r in course['samples']]);p=np.array([r['goals'][side]['position'] for r in course['samples']]);v=np.diff(p,axis=0)/np.diff(t)[:,None]
    speed=np.linalg.norm(v,axis=1);ready=np.zeros(len(speed),dtype=bool);onset=None
    for i,value in enumerate(speed):
        if value<.1:onset=None;continue
        if onset is None or i and np.dot(v[i],v[i-1])<=0:onset=t[i]
        ready[i]=t[i]>=onset+.350-1e-12
    return t,speed,ready


def continuity(intervals,course,side,*,fraction_limit=.02):
    source,speed,ready=demand_curve(course,side);rows=[];eligible=bad=longest=run=0
    for interval in intervals:
        lo,hi=interval['source_time_bounds_s'];duration=interval['wall_ns']
        indices=np.flatnonzero((source[:-1]<hi)&(source[1:]>lo))
        allowed=bool(len(indices) and lo>=0 and hi<=32 and ready[indices].all())
        minimum=float(min(speed[indices])) if allowed else None
        poor=bool(allowed and interval['measured_wall_speed_m_s']<.2*minimum)
        if allowed:eligible+=duration
        if poor:bad+=duration;run+=duration;longest=max(longest,run)
        else:run=0
        rows.append(dict(interval,eligible=allowed,requested_min_speed_m_s=minimum,below20pct=poor))
    checks=dict(eligible_at_least2s=eligible>=2_000_000_000,low_speed_maximum250ms=longest<=250_000_000,**{f'low_speed_fraction_at_most{100*fraction_limit:g}pct':eligible>0 and bad<=fraction_limit*eligible})
    return dict(checks=checks,eligible_ns=eligible,below20pct_ns=bad,longest_below20pct_ns=longest,eligible_fraction=None if not eligible else bad/eligible,fraction_limit=fraction_limit),rows


def js_proof(value):
    from teleop_v2.transport import ClockProof
    return ClockProof(value['epoch'],*[int(value[k]) for k in ('lower','upper','established','expires','drift')])


def map_original(stamp,proofs):
    bounds=[]
    for cp,received in proofs:
        lo,hi=cp.bounds(int(stamp),int(received))
        if hi<=received:bounds.append((lo,hi))
    if not bounds:raise ValueError('original_clock_coverage_missing')
    lo=max(b[0] for b in bounds);hi=min(b[1] for b in bounds)
    if lo>hi:raise ValueError('original_clock_intersections_conflict')
    return lo,hi


def map_many(stamps,proofs):
    """Exact integer vectorization of every retained proof intersection."""
    stamps=np.asarray(stamps,dtype=np.int64);lower=np.full(stamps.shape,np.iinfo(np.int64).min,dtype=np.int64);upper=np.full(stamps.shape,np.iinfo(np.int64).max,dtype=np.int64);covered=np.zeros(stamps.shape,dtype=bool)
    for cp,now in proofs:
        distance=np.maximum(now-cp.established_ns,np.maximum(abs(stamps+cp.offset_lower_ns-cp.established_ns),abs(stamps+cp.offset_upper_ns-cp.established_ns)));denominator=1_000_000-cp.drift_ppm
        drift=(distance*cp.drift_ppm+denominator-1)//denominator;lo=stamps+cp.offset_lower_ns-drift;hi=stamps+cp.offset_upper_ns+drift;usable=hi<=now
        lower=np.where(usable,np.maximum(lower,lo),lower);upper=np.where(usable,np.minimum(upper,hi),upper);covered|=usable
    if not covered.all():raise ValueError('original_clock_coverage_missing')
    if np.any(lower>upper):raise ValueError('original_clock_intersections_conflict')
    return np.column_stack((lower,upper))


def inverse_marker(marker,observed_ns=None):
    cp=js_proof(marker['clock_proof']);stamp=int(marker['original_ns'])
    def first(test):
        low,high=0,2**63-1
        while low<high:
            middle=(low+high)//2
            if test(cp.bounds(middle,stamp if observed_ns is None else int(observed_ns))):high=middle
            else:low=middle+1
        return low
    return first(lambda b:b[1]>=stamp),first(lambda b:b[0]>stamp)-1


def load_browser(directory):
    rows=[];markers={};proofs=[]
    with gzip.open(Path(directory)/'browser-originals.jsonl.gz','rt') as f:
        for line in f:
            row=json.loads(line);rows.append(row)
            if row.get('clock_proof'):
                cp=js_proof(row['clock_proof']);now=int(row['original_ns'])
                if not cp.established_ns<=now<=cp.expires_ns:raise ValueError('expired_browser_clock_receipt')
                proofs.append((cp,now))
            for marker in row.get('markers',[]):
                if marker['name'] in markers:raise ValueError('duplicate_original_marker')
                markers[marker['name']]=marker
    required={'ready','disabled_observed','motion_start','motion_end','release','park_y_released','parked','stop_motion_start','b_pressed','end'}
    if not required.issubset(markers):raise ValueError('missing_original_workflow_markers:'+str(sorted(required-set(markers))))
    if int(markers['motion_end']['original_ns'])-int(markers['motion_start']['original_ns'])<32_000_000_000:raise ValueError('complete32s_original_course_required')
    if len({m['session_epoch'] for m in markers.values()})!=1:raise ValueError('single_session_course_required')
    return rows,markers,proofs


def originals(directory):
    from teleop_v2.stream_recording import read_records
    from teleop_v2.body_physics_record import SCHEMA,decode
    streams={};physics=[];actions=[];events=[];boundaries=[];count=0
    for serial,sid,raw in read_records(Path(directory)/'originals'):
        count+=1
        if serial!=count:raise ValueError('original_record_serial_gap')
        if sid==0:
            r=pickle.loads(raw);streams[r['stream']]=r;continue
        descriptor=streams[sid]
        if descriptor['metadata'].get('encoding')==SCHEMA:physics.append(decode(raw))
        elif descriptor['name']=='browser-actions':actions.append(pickle.loads(raw))
        elif descriptor['name']=='runtime-events':events.append(pickle.loads(raw))
        elif descriptor['name']=='minimal-interval-boundaries':
            if len(raw)!=40:raise ValueError('exact_interval_boundary_size_required')
            boundaries.append(np.frombuffer(raw,dtype='<i8').copy())
    producer=json.loads((Path(directory)/'originals/producer-result.json').read_text());writer=json.loads((Path(directory)/'originals/writer-result.json').read_text())
    if not (producer['dropped']==0 and producer['drained'] is True and writer['error'] is None and producer['offered']==producer['published']==producer['consumed']==producer['written']==writer['records']==writer['last_sequence']==count):raise ValueError('complete_original_record_accounting_required')
    if not physics:raise ValueError('complete_body_originals_missing')
    return physics,actions,events,dict(records=count,physics_steps=len(physics),stream_descriptors=streams,_boundaries=boundaries)


def admitted_goals(actions):
    from teleop_v2.transport import ClockProof,decode_intent
    proof=None;goals={s:[] for s in SIDES}
    for row in actions:
        if row['kind']=='clock_proof':proof=ClockProof(**row['proof'])
        if row['kind']!='intent' or not row['admitted']:continue
        if proof is None:raise ValueError('admitted_goal_without_original_proof')
        wire=decode_intent(bytes.fromhex(row['raw_hex']));source=proof.map(wire.source_time_ns,row['received_ns'])
        goals[wire.channel].append(dict(sequence=wire.sequence,source_original_ns=source.original,earliest_ns=source.earliest_ns,latest_ns=source.latest_ns,proof_expires_ns=source.proof_expires_ns,received_ns=row['received_ns'],position=wire.position,orientation=wire.orientation))
    for side,g in goals.items():
        if len(g)<4 or any(b['sequence']<=a['sequence'] or b['source_original_ns']<=a['source_original_ns'] for a,b in zip(g,g[1:])):raise ValueError('nonvacuous_ordered_original_goals_required:'+side)
    return goals


def signed_brake_displacements(velocity, acceleration, maximum_acceleration, maximum_jerk):
    """Exact point-state extrema of cancel-acceleration then symmetric brake.

    Cancellation has monotone acceleration. Include its velocity roots, then
    the monotone zero-acceleration stop endpoint. No production bound is called.
    """
    v,a,A,J=np.broadcast_arrays(velocity,acceleration,maximum_acceleration,maximum_jerk)
    cancel=abs(a)/J;j=-np.sign(a)*J
    endpoint=v*cancel+a*cancel**2/3
    after=v+.5*a*cancel
    duration=np.where(abs(after)<=A*A/J,2*np.sqrt(abs(after)/J),abs(after)/A+A/J)
    final=endpoint+.5*after*duration
    lower=np.minimum(0.,np.minimum(endpoint,final));upper=np.maximum(0.,np.maximum(endpoint,final))
    # v + a*t + j*t*t/2 = 0; j=0 implies cancellation has zero duration.
    disc=a*a-2*j*v;root=np.sqrt(np.maximum(0.,disc));safe=np.where(j==0,1.,j)
    for r in ((-a-root)/safe,(-a+root)/safe):
        valid=(j!=0)&(disc>=0)&(r>0)&(r<cancel)
        x=v*r+a*r*r/2+j*r**3/6
        lower=np.where(valid,np.minimum(lower,x),lower);upper=np.where(valid,np.maximum(upper,x),upper)
    epsilon=64*np.finfo(float).eps*(1+abs(lower)+abs(upper))
    return lower-epsilon,upper+epsilon


def held_source_goals(goals,proofs,origin,held_begin_s):
    # A received-after-boundary packet can still carry a moving source before it.
    return [g for g in goals if map_original(g['earliest_ns'],proofs)[0]>=origin+round(held_begin_s*1e9)]


def passive_park_record(row,plant,body):
    m=np.asarray(row['body_measured']);r=np.asarray(row['body_reference'])
    return bool(np.all(abs(m[0,:17]-plant.park_position[:17])<=body.tracking_error[:17]+1e-8)
        and not row['flags']['acquired_support_enabled'] and not row['flags']['owner_support_enabled']
        and np.all(row['actuator_force']==0) and np.array_equal(r,m[:3])
        and np.max(abs(m[1,:17]))<=.002 and np.max(abs(m[2,:17]))<=.2)


def numeric_checks(samples,plant,body,dynamics,*,input_lifetime_ns=200_000_000):
    measured=np.array([r['body_measured'] for r in samples]);reference=np.array([r['body_reference'] for r in samples]);w=np.array([r['wheel_measured'] for r in samples]);wr=np.array([r['wheel_reference'] for r in samples]);q=np.array([r['qpos'] for r in samples]);v=np.array([r['qvel'] for r in samples]);a=np.array([r['qacc'] for r in samples]);force=np.array([r['actuator_force'] for r in samples]);checks={}
    checks['all_states_finite']=all(np.isfinite(x).all() for x in (measured,reference,w,wr,q,v,a,force))
    checks['measured_positions_match_raw']=bool(np.array_equal(q[:,plant.body_qids],measured[:,0]) and np.array_equal(v[:,plant.body_dofs],measured[:,1]) and np.array_equal(a[:,plant.body_dofs],measured[:,2]))
    for label,values,bounds in (('body_velocity',measured[:,1],body.motion_velocity),('body_acceleration',measured[:,2],body.array('acceleration')),('body_effort',measured[:,3],body.array('effort')),('body_reference_velocity',reference[:,1],body.reference_velocity),('body_reference_acceleration',reference[:,2],body.reference_acceleration)):
        checks[label]=bool(np.all(abs(values)<=bounds+1e-8))
    checks['body_tracking']=bool(np.all(abs(measured[:,0]-reference[:,0])<=body.tracking_error+1e-8))
    checks['body_joint_reserves']=bool(np.all(measured[:,0]>=body.lower-1e-8) and np.all(measured[:,0]<=body.upper+1e-8))
    # Independent closed-form absolute box: cancel acceleration, then a
    # symmetric triangular/trapezoidal stop. These are numerical reserves.
    speed=abs(reference[:,1]);accel=abs(reference[:,2]);jerk=body.reference_jerk;cap=body.reference_acceleration
    peak=speed+accel**2/(2*jerk);stop=np.where(peak<=cap**2/jerk,2*np.sqrt(peak/jerk),peak/cap+cap/jerk)
    duration=accel/jerk+stop;travel=speed*accel/jerk+accel**3/(3*jerk**2)+.5*peak*stop
    checks['numeric_braking_time_travel_velocity_reserves']=bool(np.all(duration<=body.max_brake_time+1e-8) and np.all(travel<=body.max_brake_travel+1e-8) and np.all(peak<=body.motion_velocity+1e-8))
    brake_lower,brake_upper=signed_brake_displacements(reference[:,1],reference[:,2],cap,jerk)
    checks['numeric_braking_internal_joint_reserves']=bool(np.all(reference[:,0]+brake_lower-body.tracking_error>=body.lower-1e-8) and np.all(reference[:,0]+brake_upper+body.tracking_error<=body.upper+1e-8))

    for name,x,limit,order in (('body_difference_acceleration',measured[:,1],body.array('acceleration'),1),('body_difference_jerk',measured[:,2],body.array('jerk'),1),('body_difference_second_difference_jerk',measured[:,1],body.array('jerk'),2),('body_reference_jerk',reference[:,2],body.reference_jerk,1)):
        checks[name]=bool(np.all(abs(np.diff(x,n=order,axis=0))/DT**order<=limit+1e-6))
    wl=dynamics.wheels
    for label,x,limit in (('wheel_reference_velocity',wr[:,1],wl.reference_velocity_rad_s),('wheel_reference_acceleration',wr[:,2],wl.reference_acceleration_rad_s2),('wheel_velocity',w[:,1],wl.velocity_rad_s),('wheel_acceleration',w[:,2],wl.acceleration_rad_s2),('wheel_effort',w[:,3],wl.effort_nm),('wheel_difference_acceleration',np.diff(w[:,1],axis=0)/DT,wl.acceleration_rad_s2),('wheel_difference_jerk',np.diff(w[:,2],axis=0)/DT,wl.jerk_rad_s3),('wheel_difference_second_difference_jerk',np.diff(w[:,1],n=2,axis=0)/DT**2,wl.jerk_rad_s3),('wheel_reference_jerk',np.diff(wr[:,2],axis=0)/DT,wl.reference_jerk_rad_s3),('wheel_tracking_velocity',w[:,1]-wr[:,1],wl.tracking_velocity_rad_s)):
        checks[label]=bool(np.all(abs(x)<=limit+1e-6))
    for label,sl,limits in (('linear',slice(0,3),(dynamics.root.linear_velocity_m_s,dynamics.root.linear_acceleration_m_s2,dynamics.root.linear_jerk_m_s3)),('angular',slice(3,6),(dynamics.root.angular_velocity_rad_s,dynamics.root.angular_acceleration_rad_s2,dynamics.root.angular_jerk_rad_s3))):
        for suffix,x,bound in (('velocity',v[:,sl],limits[0]),('acceleration',a[:,sl],limits[1]),('difference_acceleration',np.diff(v[:,sl],axis=0)/DT,limits[1]),('difference_jerk',np.diff(a[:,sl],axis=0)/DT,limits[2]),('difference_second_difference_jerk',np.diff(v[:,sl],n=2,axis=0)/DT**2,limits[2])):checks['root_'+label+'_'+suffix]=bool(np.all(np.linalg.norm(x,axis=1)<=bound+1e-6))
    off=np.array([not r['flags']['acquired_support_enabled'] for r in samples]);checks['every_acquired_motor_off_force_exactly_zero']=bool(off.any() and np.all(force[off]==0))
    ordinary=[]
    for r in samples:
        for authority in r['authority']:
            if authority['mode']!='pursuit' or r['operation']['phase']=='parking':continue
            source=authority['source'];now=r['original_ns']
            ordinary.append(source is not None and source['latest_ns']<=now<=source['proof_expires_ns'] and now-source['earliest_ns']<input_lifetime_ns and now<authority['deadline_ns']<=source['earliest_ns']+input_lifetime_ns and authority['budget_ns'] is not None and authority['budget_ns']>=0)
    checks['ordinary_original'+str(input_lifetime_ns//1_000_000)+'ms_and_deadlines']=bool(ordinary and all(ordinary))
    return checks


def frame_key(reference):
    if isinstance(reference,str):
        value=json.loads(reference)
        if isinstance(value,list) and len(value)==3:return tuple(value)
        reference=value
    return reference['epoch'],reference['frame_id'],reference['profile_hash']


def witness_checks(samples,actions,browser,proofs,*,video_lifetime_ns=500_000_000):
    from teleop_v2.transport import ClockProof,decode_intent
    checks={};detail={};captures={frame_key(c['capture']['reference']):c['capture'] for row in browser for c in row.get('captures',[])};draws={}
    for row in browser:
        for d in row.get('draws',[]):
            if d['displayed']:draws.setdefault(frame_key(d['reference']),[]).append(d)
    exact={r['original_ns']:r for r in samples};geometry=[];used=set();admissions=[];proof=None;state=[]
    for row in actions:
        if row['kind']=='clock_proof':proof=ClockProof(**row['proof'])
        if row['kind']!='intent' or not row['admitted']:continue
        wire=decode_intent(bytes.fromhex(row['raw_hex']));key=(wire.frame_epoch,wire.frame_id,wire.profile_hash);capture=captures.get(key);used.add(key)
        if capture is None or proof is None:admissions.append(False);continue
        shown=proof.map(wire.presented_ns,row['received_ns']);available=[d for d in draws.get(key,[]) if int(d['finished_ns'])<=wire.presented_ns]
        admissions.append(bool(available and capture['source']['clock_epoch']=='local-monotonic' and int(capture['source']['original_ns'])<=row['received_ns'] and row['received_ns']-int(capture['source']['original_ns'])<video_lifetime_ns and wire.presented_ns<=wire.source_time_ns<wire.presentation_valid_until_ns and shown.latest_ns<=row['received_ns']))
        # Adoption of an older presented object may correctly be refused after a
        # newer presentation. Exact original capture/draw validity is checked above.
        state.append(wire.state_binding is not None and row.get('state_witness_adopted') is True and admissions[-1])
    for key in used:
        capture=captures.get(key)
        if capture is None:geometry.append(False);continue
        r=exact.get(int(capture['source']['original_ns']))
        if r is None:geometry.append(False);continue
        B=np.asarray(capture['base_world']).reshape(4,4);raw=np.asarray(r['base_world']);w={side:(p,R) for side,p,R in capture['wrists_world']}
        geometry.append(bool(np.max(abs(B[:3,3]-raw[:3]))<=1e-9 and np.max(abs(B[:3,:3]-raw[3:].reshape(3,3)))<=1e-9 and all(np.max(abs(np.asarray(w[side][0])-r['wrists_world'][k,:3]))<=1e-9 and np.max(abs(np.asarray(w[side][1])-r['wrists_world'][k,3:]))<=1e-9 for k,side in enumerate(SIDES))))
    checks['every_admitted_intent_exact_draw_capture_original_freshness']=bool(admissions and all(admissions));checks['every_admitted_state_presentation_witness']=bool(state and all(state));checks['every_used_capture_exact_measured_wrist_base_geometry']=bool(geometry and all(geometry));detail.update(admitted_intents=len(admissions),used_captures=len(used),geometry_bindings=len(geometry))
    return checks,detail


def media_checks(browser,markers):
    checks={};detail={};draws=[d for row in browser for d in row.get('draws',[])];captures=[c for row in browser for c in row.get('captures',[])];inputs=[v for row in browser for v in row.get('samples',[])]
    checks['browser_histories_complete']=bool(browser and all(not r.get('errors') and not r.get('probe_errors') and r['frameHistory']['dropped']==0 and r['frameRequests']['dropped']==0 and r['http']['counts']['historyDropped']==0 and r['clocks']['dropped']==0 and r['sessions']['eventsDropped']==0 for r in browser))
    checks['input_source_originals_strict']=bool(inputs and all(int(b['source_ns'])>int(a['source_ns']) for a,b in zip(inputs,inputs[1:])))
    checks['three_original_active_X_presses']=sum(v['x'] and (i==0 or not inputs[i-1]['x']) for i,v in enumerate(inputs))==3
    checks['direct_stick_clicks_unused']=bool(inputs and all(not v['controllers'][side]['stick_pressed'] for v in inputs for side in SIDES))
    refs={frame_key(c['capture']['reference']) for c in captures}
    checks['every_draw_binds_original_capture']=bool(draws and all(not d['displayed'] or frame_key(d['reference']) in refs for d in draws))
    checks['RGB640x400_dimensions']=bool(captures and all(c['capture'][side]['width']==640 and c['capture'][side]['height']==400 for c in captures for side in SIDES))
    for name,a,b in (('full',int(markers['ready']['original_ns']),int(markers['end']['original_ns'])),('moving',int(markers['motion_start']['original_ns']),int(markers['motion_end']['original_ns']))):
        distinct=[];last=None
        for d in draws:
            if not a<=int(d['finished_ns'])<=b or not d['displayed']:continue
            key=frame_key(d['reference'])
            if key==last:continue
            last=key;distinct.append(int(d['finished_ns']))
        gaps=np.diff([a,*distinct,b]);elapsed=(b-a)/1e9;hz=len(distinct)/elapsed
        checks[name+'_software_distinct22p5Hz']=hz>=22.5;checks[name+'_notice_gap_p99_150ms_max250ms']=bool(len(gaps) and np.quantile(gaps,.99)<=150_000_000 and max(gaps)<=250_000_000)
        detail[name]=dict(distinct_submissions=len(distinct),elapsed_s=elapsed,submissions_per_s=hz,p99_notice_gap_ns=float(np.quantile(gaps,.99)),maximum_notice_gap_ns=int(max(gaps)))
    return checks,detail


def interval_collision_checks(samples,boundaries,events,*,input_lifetime_ns=200_000_000):
    checks={};detail={};table={r['physics_revision']:r for r in samples}
    checks['every_original_interval_has_exact_boundary']=len(boundaries)==len(samples)
    bound={};valid=[];fresh=[]
    for b in boundaries:
        prior,prior_ns,fence,revision,acquired=map(int,b);row=table.get(revision)
        okay=row is not None and revision==prior+1 and acquired==row['original_ns'] and prior_ns<=fence<=acquired and (prior not in table or prior_ns==table[prior]['original_ns'])
        valid.append(okay);bound[revision]=(prior,prior_ns,fence)
        if not okay:continue
        for a in row['authority']:
            if a['mode']!='pursuit' or row['operation']['phase']=='parking':continue
            source=a['source'];fresh.append(source is not None and source['latest_ns']<=fence and fence+2_000_000<source['earliest_ns']+input_lifetime_ns and fence+2_000_000<min(source['proof_expires_ns'],a['deadline_ns']) and fence-prior_ns<250_000_000)
    checks['all_original_boundaries_and_feedback250ms']=bool(valid and all(valid));checks['every_authorized_interval_original'+str(input_lifetime_ns//1_000_000)+'ms']=bool(fresh and all(fresh))
    collisions=[e for e in events if e.get('kind')=='minimal_collision_sample'];by_revision={e['revision']:e for e in collisions};binding=[];expected=0
    seen=set()
    for row in samples:
        if not row['flags']['owner_support_enabled'] or row['owner_cycle_index'] in seen:continue
        seen.add(row['owner_cycle_index']);expected+=1;before=bound.get(row['physics_revision']);event=None if before is None else by_revision.get(before[0])
        binding.append(event is not None and event['sample_ns']==before[1] and event['checked_ns']<=before[2] and event['result']['accepted'] is True and event['result']['reason']=='clear' and event['result']['snapshot'] in ('measured','next_reference') and event['result']['elapsed_ns']<=8_000_000 and np.array_equal(np.asarray(event['reference']),row['body_reference'][0]))
    checks['every_supported_cycle_measured_next_reference_snapshot']=bool(expected and all(binding))
    checks['no_normal_runtime_faults_or_collision_Holds']=not any(e.get('kind')=='minimal_fault' or e.get('kind')=='minimal_runtime_event' and e.get('event',{}).get('kind')=='collision_hold' for e in events)
    detail.update(boundary_records=len(boundaries),collision_samples=len(collisions),expected_supported_cycle_snapshots=expected)
    return checks,detail


def mapping_checks(actions,browser):
    from teleop_v2.transport import decode_intent
    from teleop_v2.mapping import quaternion_matrix
    sources={int(v['source_ns']):v for row in browser for v in row.get('samples',[])};bindings={}
    for row in browser:
        for b in row.get('grant_bindings',[]):bindings[b['action_id']]=b
    starts={}
    for row in actions:
        if row['kind']=='action' and row.get('ack') and row['ack']['accepted']:
            wire=json.loads(bytes.fromhex(row['raw_hex']))
            if wire['action_type']=='begin_grab':starts[wire['action_id']]=wire['source_time_ns']
    binding_by_side={side:sorted([dict(b,start_source_ns=starts[b['action_id']]) for b in bindings.values() if b['side']==side and b['action_id'] in starts],key=lambda b:int(b['start_source_ns'])) for side in SIDES};gain=browser[0].get('translation_gain',2.);attachment=np.array(browser[0].get('attachment',[0,0,0]));values=[];maximum=0.
    for row in actions:
        if row['kind']!='intent' or not row['admitted']:continue
        w=decode_intent(bytes.fromhex(row['raw_hex']));source=sources.get(w.source_time_ns);eligible=[b for b in binding_by_side[w.channel] if int(b['start_source_ns'])<=w.source_time_ns]
        if source is None or not eligible:values.append(False);continue
        b=eligible[-1];controller=source['controllers'][w.channel]['pose'];anchor=b['anchor'];c0=b['controller_anchor'];B=np.asarray(b['rotation_bx']);C=quaternion_matrix(controller['orientation']);C0=quaternion_matrix(c0['orientation']);A=quaternion_matrix(anchor['orientation']);expected=np.asarray(anchor['position'])+gain*B@(np.asarray(controller['position'])+C@attachment-np.asarray(c0['position'])-C0@attachment);expected_R=B@C@C0.T@B.T@A;error=float(np.linalg.norm(expected-np.asarray(w.position)));maximum=max(maximum,error);values.append(error<=1e-8 and np.max(abs(expected_R-quaternion_matrix(w.orientation)))<=1e-8)
    return dict(every_admitted_controller_mapping_exact_across_X=bool(values and all(values))),dict(compared_intents=len(values),maximum_position_error_m=maximum,recorded_grab_bindings=len(bindings))


def body_axis_checks(samples,markers,proofs,mapped_times=None,course=None):
    origin=int(markers['motion_start']['original_ns']);bounds=(map_many([r['original_ns'] for r in samples],proofs) if mapped_times is None else mapped_times)-origin;bounds=bounds/1e9;body=np.array([r['body_measured'] for r in samples]);velocity=np.array([r['qvel'][:6] for r in samples]);B=np.array([r['base_world'][3:] for r in samples]).reshape(-1,3,3);local=np.einsum('nji,nj->ni',B,velocity[:,:3]);checks={};detail={}
    for name,a,b,values,sign,threshold in (('forward',2.,3.5,local[:,0],1,.01),('backward',6.5,7.8,local[:,0],-1,.01),('turn_clockwise',10.,10.8,velocity[:,5],-1,.01),('turn_counterclockwise',13.,13.8,velocity[:,5],1,.01),('torso_up',4.5,5.8,body[:,1,16],1,.001),('torso_down',8.5,9.8,body[:,1,16],-1,.001)):
        a,b=(course or {}).get('body_axis_windows_s',{}).get(name,(a,b))
        selected=(bounds[:,0]>=a)&(bounds[:,1]<=b);average=None if not selected.any() else float(np.mean(values[selected]));checks[name+'_requested_sign']=average is not None and sign*average>threshold;detail[name]=average
    for name,a,b,values in (('base_neutral',8.8,8.95,np.linalg.norm(velocity[:,:3],axis=1)),('torso_neutral',6.8,6.95,abs(body[:,1,16]))):
        a,b=(course or {}).get('body_axis_windows_s',{}).get(name,(a,b))
        selected=(bounds[:,0]>=a)&(bounds[:,1]<=b);checks[name+'_measured_braking']=bool(selected.any() and max(values[selected])<=.002)
    selected=(bounds[:,0]>=1.)&(bounds[:,1]<=25.)
    checks['both_head_axes_moved']=bool(selected.any() and np.ptp(body[selected,0,14])>.1 and np.ptp(body[selected,0,15])>.1)
    return checks,detail


def check_status(checks):
    """Preserve unknown observations; no unknown scalar can satisfy a gate."""
    if any(value is not None and not bool(value) for value in checks.values()):return 'Fail'
    if not checks or any(value is None for value in checks.values()):return 'Incomplete'
    return 'Pass'


def pre_stop_cycle_pair(t,finals,received):
    """Choose fresh complete cycles before Stop could affect measured motion."""
    if type(received)is not int or received<0:return None
    pre=finals[t[finals]<received]
    if len(pre)<2:return None
    first,last=map(int,pre[-2:])
    if not 0<t[last]-t[first]<=100_000_000 or not 0<received-t[last]<=100_000_000:return None
    return first,last


def lifecycle_checks(samples,actions,browser,markers,plant,body,dynamics,relative):
    checks={};detail={};t=np.array([r['original_ns'] for r in samples],dtype=np.int64);sim=np.array([r['simulation_time_s'] for r in samples]);measured=np.array([r['body_measured'] for r in samples]);reference=np.array([r['body_reference'] for r in samples]);wheels=np.array([r['wheel_measured'] for r in samples]);wr=np.array([r['wheel_reference'] for r in samples]);phases=np.array([r['operation']['phase'] for r in samples]);flags=[r['flags'] for r in samples]
    parsed=[]
    for row in actions:
        if row['kind']=='action' and row.get('ack') and row['ack']['accepted']:
            wire=json.loads(bytes.fromhex(row['raw_hex']));parsed.append((row,wire))
    enables=[r for r,w in parsed if w['action_type']=='y' and w['payload']['pressed'] and r['ack']['reason']=='enable_acknowledged']
    checks['startup_and_fresh_reenable_observed']=len(enables)==2
    first_enabled=next((i for i,f in enumerate(flags) if f['operator_enabled']),None)
    checks['startup_disabled250ms3cycles']=first_enabled is not None and first_enabled>=60 and t[first_enabled-1]-t[0]>=250_000_000 and all(not f['owner_support_enabled'] and not f['operator_enabled'] for f in flags[:first_enabled])
    park_ix=np.flatnonzero(phases=='parking');parked_ix=np.flatnonzero(phases=='parked_disabled')
    checks['exact_one_finite_park']=bool(len(park_ix) and len(parked_ix) and len(set(samples[i]['operation']['generation'] for i in park_ix))==1 and np.all(np.diff(park_ix)==1))
    if len(park_ix) and len(parked_ix):
        first=int(park_ix[0]);last=int(parked_ix[0]);op=samples[first]['operation']
        checks['park_completed_within_original20s']=op['deadline_ns']-op['admitted_ns']==20_000_000_000 and 0<=t[last]-op['admitted_ns']<20_000_000_000 and not any(phases[first:last]=='supported_hold')
        checks['measured_park_and_motor_off']=passive_park_record(samples[last],plant,body)
        detail['park']=dict(admitted_ns=op['admitted_ns'],deadline_ns=op['deadline_ns'],observed_parked_ns=int(t[last]),first_park_revision=samples[first]['physics_revision'],parked_revision=samples[last]['physics_revision'])
    else:checks['park_completed_within_original20s']=checks['measured_park_and_motor_off']=False
    grabs=[(r,w) for r,w in parsed if w['action_type']=='begin_grab']
    checks['fresh_direct_wrist_grabs_both_episodes']=all(sum(w['channel']==side and w['payload'].get('selection',{}).get('mode')=='direct_proximity_v1' for r,w in grabs)>=2 for side in SIDES)
    recenter=[]
    for row in browser:
        for event in row.get('sessions',{}).get('events',[]):
            if event.get('kind')=='recenter' and event not in recenter:recenter.append(event)
    checks['three_active_grab_recenters']=len(recenter)==3 and all(row['state']['granted']==['left','right'] or set(row['state']['granted'])==set(SIDES) for row in browser if row['phase']=='course')
    checks['recenter_no_calibration_or_grab_fence']=len({tuple(row['state']['grabGenerations']) for row in browser if row['phase']=='course'})==1 and len({row['state']['stamp']['calibration_revision'] for row in browser if row['phase']=='course'})==1
    release_time=inverse_marker(markers['release'])[0];park_time=int(t[park_ix[0]]) if len(park_ix) else release_time
    release_window=(t>=release_time)&(t<park_time);checks['release_retains_enable_support']=bool(release_window.any() and all(f['operator_enabled'] and f['owner_support_enabled'] for i,f in enumerate(flags) if release_window[i]))
    quiet=np.max(abs(measured[:,1,:14]),axis=1)<=.002;quiet&=np.max(abs(measured[:,2,:14]),axis=1)<=.2;quiet&=np.max(abs(reference[:,1:3,:14]),axis=(1,2))<=1e-9
    checks['release_brakes_and_confirms100ms_rest']=continuous_window(t,sim,quiet&release_window,.1,release_time+800_000_000) is not None
    marker=inverse_marker(markers['stop_motion_start'])[0]
    # The owner dispatch timestamp can locate a candidate only; it must never
    # replace a missing/invalid original native ingress receipt in the metric.
    stop=[(r,w) for r,w in parsed if w['action_type']=='b' and w['payload']['pressed'] and r['ack'].get('reason')=='stopped' and r.get('received_ns',-1)>=marker]
    if not stop:checks['moving_Stop_original_received']=None;checks['received_Stop_recognition65ms']=None;detail['Stop_unavailable']='no_accepted_stop';return checks,detail
    event=stop[0][0];received=event.get('native_received_ns');dispatch=event.get('received_ns')
    if type(received)is not int or type(dispatch)is not int or not 0<=received<=dispatch:
        checks['moving_Stop_original_received']=None;checks['received_Stop_recognition65ms']=None;detail['Stop_unavailable']='native_receipt_missing_or_invalid';return checks,detail
    if received<marker:
        checks['moving_Stop_original_received']=None;checks['received_Stop_recognition65ms']=None;detail['Stop_unavailable']='native_receipt_before_stop_window';return checks,detail
    stamp=event['ack'].get('stamp',{});stop_generation=stamp.get('stop_generation');session=stamp.get('session_epoch')
    if type(stop_generation)is not int or type(session)is not str or not session:
        checks['moving_Stop_original_received']=None;checks['received_Stop_recognition65ms']=None;detail['Stop_unavailable']='stop_ack_identity_missing';return checks,detail
    receipt_idx=int(np.searchsorted(t,received));idx=int(np.searchsorted(t,dispatch));before=max(0,idx-1)
    stop_flags=[i for i in range(receipt_idx,len(samples)) if flags[i]['stop_latched'] and samples[i]['session']==session and samples[i]['context'][0]==stop_generation]
    checks['moving_Stop_original_received']=True
    checks['received_Stop_recognition65ms']=(bool(t[stop_flags[0]]-received<=65_000_000) if stop_flags else
        False if len(t) and t[-1]>=received+65_000_000 else None)
    checks['final_Stop_latched']=flags[-1]['stop_latched'];checks['Stop_support_retained']=all(f['owner_support_enabled'] for f in flags[idx:]);checks['no_pursuit_after_Stop']=all(a['mode']!='pursuit' for r in samples[idx:] for a in r['authority'])
    checks['Stop_motion_at_most6s']=int(markers['b_pressed']['original_ns'])-int(markers['stop_motion_start']['original_ns'])<=6_000_000_000
    finals=np.flatnonzero(np.r_[np.diff([r['owner_cycle_index'] for r in samples])!=0,True]);pair=pre_stop_cycle_pair(t,finals,received);moving_speeds={}
    for k,side in enumerate(SIDES):moving_speeds[side]=float(np.linalg.norm(relative[pair[1],k]-relative[pair[0],k])/((t[pair[1]]-t[pair[0]])/1e9)) if pair is not None else None
    checks['both_arms_moving100mm_s_before_Stop']=all(v>=.1 for v in moving_speeds.values()) if pair is not None else None
    checks['base_moving150mm_s_before_Stop']=float(np.linalg.norm(samples[pair[1]]['qvel'][:3]))>=.15 if pair is not None else None
    checks['torso_moving_before_Stop']=abs(measured[pair[1],1,16])>.001 if pair is not None else None
    rest={}
    for name,indices in (('left',slice(0,7)),('right',slice(7,14)),('head',slice(14,16)),('torso',slice(16,17)),('steering',slice(17,20))):
        quiet=(np.max(abs(measured[:,1,indices]),axis=1)<=.002)&(np.max(abs(measured[:,2,indices]),axis=1)<=.2)&(np.max(abs(reference[:,1:3,indices]),axis=(1,2))<=1e-9)&(t>=dispatch)
        accepted=continuous_window(t,sim,quiet,.1,dispatch+round(float(max(body.max_brake_time[indices]))*1e9));travel=np.max(abs(measured[before:,0,indices]-measured[before,0,indices]),axis=0)
        checks[name+'_Stop_brake_time_travel100ms_rest']=accepted is not None and bool(np.all(travel<=body.max_brake_travel[indices]+1e-8));rest[name]=None if accepted is None else dict(accepted_ns=int(t[accepted[1]]),maximum_travel=float(max(travel)))
    quiet=(np.max(abs(wheels[:,1]),axis=1)<=.002)&(np.max(abs(wheels[:,2]),axis=1)<=.2)&(np.max(abs(wr[:,1:3]),axis=(1,2))<=1e-9)&(t>=dispatch)
    accepted=continuous_window(t,sim,quiet,.1,dispatch+round(dynamics.wheels.max_brake_time_s*1e9));checks['wheel_Stop_brake_time_travel100ms_rest']=accepted is not None and bool(np.max(abs(wheels[before:,0]-wheels[before,0]))<=dynamics.wheels.max_brake_travel_rad+1e-8)
    velocity=np.array([r['qvel'][:6] for r in samples]);acceleration=np.array([r['qacc'][:6] for r in samples]);quiet=(np.max(abs(velocity),axis=1)<=.002)&(np.max(abs(acceleration),axis=1)<=.2)&(t>=dispatch);accepted=continuous_window(t,sim,quiet,.1,dispatch+round(dynamics.root.max_brake_time_s*1e9));position=np.array([r['qpos'][:3] for r in samples]);checks['root_Stop_brake_time_travel100ms_rest']=accepted is not None and float(np.max(np.linalg.norm(position[before:]-position[before],axis=1)))<=dynamics.root.max_linear_brake_travel_m+1e-8
    orientation=np.array([r['qpos'][3:7] for r in samples]);angular_travel=2*np.arccos(np.clip(abs(orientation[before:]@orientation[before]),0,1));checks['root_Stop_angular_travel']=bool(max(angular_travel)<=dynamics.root.max_angular_brake_travel_rad+1e-8)
    detail['Stop']=dict(received_ns=received,dispatch_started_ns=dispatch,stop_generation=stop_generation,session_epoch=session,first_flag_ns=None if not stop_flags else int(t[stop_flags[0]]),moving_TCP_speed_m_s=moving_speeds,moving_velocity_basis='two_complete_cycles_before_native_receipt',moving_original_ns=None if pair is None else [int(t[i])for i in pair],groups=rest)
    return checks,detail


def analyze(directory,candidate,course_path,browser_directory,*,continuity_fraction=.02,latency_profile_name="local-v1"):
    directory=Path(directory);candidate=Path(candidate).resolve();course_path=Path(course_path)
    original_files=sorted((directory/'originals').glob('*.tv2r'));original_files += [Path(browser_directory)/'browser-originals.jsonl.gz',Path(browser_directory)/'browser-result.json',directory/'qualification-manifest.json',course_path]
    input_stats={p:(p.stat().st_size,p.stat().st_mtime_ns) for p in original_files}
    sys.path[:0]=[str(Path(__file__).parent),str(candidate/'src')]
    from teleop_v2.latency_profile import latency_profile
    timing=latency_profile(latency_profile_name)
    from qualification_course import validate
    from runtime import configuration
    from teleop_v2.mapping import quaternion_matrix
    course=json.loads(course_path.read_text());validate(course);cfg=configuration(candidate,latency_profile_name=latency_profile_name);_,body,dynamics,_=cfg.load();plant=cfg.plant()
    samples,actions,events,inventory=originals(directory);boundaries=inventory.pop('_boundaries');browser,markers,proofs=load_browser(browser_directory);goals=admitted_goals(actions)
    manifest=json.loads((directory/'qualification-manifest.json').read_text())
    if manifest.get('latency_profile','local-v1')!=latency_profile_name:raise ValueError('recorded_latency_profile_mismatch')
    checks=dict(exact_source_binding=bool(manifest['source_files_sha256']) and all(digest(p)==h for p,h in manifest['source_files_sha256'].items()) and manifest['configuration_identity']==course['configuration_identity']==cfg.identity and manifest['model_identity']==course['model_identity']==plant.model.identity and manifest['course_sha256']==digest(course_path))
    close=json.loads((directory/'preview-result.json').read_text());records=close.get('minimal_records',close.get('qualification_records'))
    checks['owner_close_rest_cleanup_no_fault']=close.get('rest_at_close') is True and close.get('cleanup_errors')==[] and close.get('faults')==[]
    checks['complete_original_diagnostic_receipts']=bool(records and records.get('complete') is True and records.get('event_loss') is False and records.get('event_drops')==0 and records.get('physics',{}).get('guard_rejected')==0 and close.get('recorder',{}).get('drained') is True)
    t=np.array([r['original_ns'] for r in samples],dtype=np.int64);sim=np.array([r['simulation_time_s'] for r in samples]);rev=np.array([r['physics_revision'] for r in samples]);cycle=np.array([r['owner_cycle_index'] for r in samples])
    checks['all_original_physics_advances']=bool(np.all(np.diff(t)>0) and np.all(np.diff(rev)==1) and np.all(abs(np.diff(sim)-DT)<1e-10))
    final=np.flatnonzero(np.r_[np.diff(cycle)!=0,True]);counts=np.unique(cycle,return_counts=True)[1]
    checks['exact20substeps_per_complete_cycle']=bool(np.all(counts==20) and len(final)==len(counts) and np.all(np.diff(cycle[final])==1))
    checks.update(numeric_checks(samples,plant,body,dynamics,input_lifetime_ns=timing.input_ns))
    for side in SIDES:
        g=goals[side];by_original={r['source_original_ns']:r for r in g};received=np.array([r['received_ns'] for r in g],dtype=np.int64);last=None;bound=[]
        for row in samples:
            authority=next(a for a in row['authority'] if a['group']==side);source=authority['source']
            if authority['mode']!='pursuit' or source is None or source['original_ns']==last or row['operation']['phase']=='parking':continue
            last=source['original_ns'];exact=by_original.get(last);latest=int(np.searchsorted(received,row['original_ns'],side='right'))-1
            if exact is None or latest<0:bound.append(False);continue
            # Correlated original clock differences retain declared100ppm.
            delta=g[latest]['source_original_ns']-last;lag=(delta*1_000_000+999_899)//999_900
            bound.append(0<=lag<=80_000_000 and source['earliest_ns']==exact['earliest_ns'] and source['latest_ns']==exact['latest_ns'])
        checks[side+'_every_commit_exact_original_lag80ms']=bool(bound and all(bound))

    base=np.array([r['base_world'] for r in samples]);wrists=np.array([r['wrists_world'] for r in samples]);rotation=base[:,3:].reshape(-1,3,3)
    relative=np.einsum('nji,nkj->nki',rotation,wrists[:,:,:3]-base[:,None,:3]);orient=np.einsum('nji,nkjl->nkil',rotation,wrists[:,:,3:].reshape(-1,2,3,3))
    start=inverse_marker(markers['motion_start']);end=inverse_marker(markers['motion_end']);moving=(t[final]>=start[0])&(t[final]<=end[1]);ix=final[moving]
    if len(ix)<3 or t[final[0]]>start[0] or t[final[-1]]<end[1]:raise ValueError('complete_original_course_coverage_required')
    checks['all_original_records_drained']=True
    arms={};interval_details={};mapped_times=np.full((len(t),2),np.iinfo(np.int64).max,dtype=np.int64);clock_eligible=t<=end[1]+timing.input_ns;mapped_times[clock_eligible]=map_many(t[clock_eligible],proofs)
    for k,side in enumerate(SIDES):
        g=[v for v in goals[side] if start[0]<=v['received_ns']<=end[1]]
        if len(g)<10:raise ValueError('missing_admitted_course_goals:'+side)
        position=relative[ix,k];wall=np.diff(t[ix])/1e9;speed=np.linalg.norm(np.diff(position,axis=0),axis=1)/wall;span=float(np.linalg.norm(np.ptp(position,axis=0)))
        fit=endpoint_fit(t[final],relative[final,k],g);checks[side+'_excursion_250mm_and80pct']=span>=max(.25,.8*course['source_spans_m'][side]);checks[side+'_wall_peak150mm_s']=bool(max(speed)>=.15);checks[side+'_time_above100mm_s']=bool(sum(wall[speed>.1])>1.)
        checks[side+f'_source_endpoint_delay_below{timing.endpoint_fit_ns//1_000_000}ms']=all(v is not None and v['delay_ns']<timing.endpoint_fit_ns for v in fit.values());checks[side+'_source_endpoint_RMS50mm']=all(v is not None and v['rms_m']<=.05 for v in fit.values())
        oracle=[]
        for i in final:
            fk=plant.model.wrist_poses(samples[i]['qpos'])[side];oracle.append(np.linalg.norm(relative[i,k]-fk.translation))
        checks[side+'_independent_FK_1micrometre']=bool(max(oracle)<=1e-6)
        intervals=[];origin=int(markers['motion_start']['original_ns'])
        selected=final[(t[final]>=start[0]-100_000_000)&(t[final]<=end[1]+100_000_000)]
        if len(selected)<2 or t[selected[0]]>start[0] or t[selected[-1]]<end[1]:raise ValueError('original_window_boundary_coverage_missing')
        for a,b in zip(selected,selected[1:]):
            before=mapped_times[a];after=mapped_times[b]
            if after[1]<origin or before[0]>int(markers['motion_end']['original_ns']):continue
            intervals.append(dict(owner_start_ns=int(t[a]),owner_end_ns=int(t[b]),wall_ns=int(t[b]-t[a]),physics_revisions=[int(rev[a]),int(rev[b])],source_time_bounds_s=[(before[0]-origin)/1e9,(after[1]-origin)/1e9],measured_wall_speed_m_s=float(np.linalg.norm(relative[b,k]-relative[a,k])/((t[b]-t[a])/1e9))))
        smooth,interval_details[side]=continuity(intervals,course,side,fraction_limit=continuity_fraction);checks[side+'_continuity']=all(smooth['checks'].values())
        held=held_source_goals(g,proofs,origin,course['held_goal_begin_s'])
        settled=None
        if held:
            goal=held[0];wanted=np.array(goal['position']);R=quaternion_matrix(goal['orientation']);error=np.linalg.norm(relative[:,k]-wanted,axis=1);angle=np.arccos(np.clip((np.trace(np.einsum('ij,njk->nik',R.T,orient[:,k]),axis1=1,axis2=2)-1)/2,-1,1));indices=slice(0,7) if k==0 else slice(7,14);measured=np.array([r['body_measured'] for r in samples]);reference=np.array([r['body_reference'] for r in samples]);received=np.array([v['received_ns'] for v in held]);latest=np.searchsorted(received,t,side='right')-1
            fresh=np.array([j>=0 and v-held[j]['earliest_ns']<timing.input_ns and v<=held[j]['proof_expires_ns'] for j,v in zip(latest,t)]);good=fresh&(error<=.005)&(angle<=math.radians(2))&(t>=goal['received_ns'])
            constant=all(np.linalg.norm(np.array(v['position'])-wanted)<1e-8 and np.max(abs(quaternion_matrix(v['orientation'])-R))<1e-8 for v in held);settled=continuous_window(t,sim,good,.5,goal['earliest_ns']+5_000_000_000)
            checks[side+'_fresh_constant_goal_held5s']=constant and held[-1]['earliest_ns']-goal['earliest_ns']>=5_000_000_000
        else:checks[side+'_fresh_constant_goal_held5s']=False
        checks[side+'_settled5mm2deg500mswithin5s']=settled is not None
        arms[side]=dict(excursion_m=span,wall_peak_m_s=float(max(speed)),wall_s_above100mm_s=float(sum(wall[speed>.1])),endpoint_fit=fit,continuity=smooth,settling_revisions=None if settled is None else [int(rev[settled[0]]),int(rev[settled[1]])],FK_maximum_m=float(max(oracle)))
    mapping,mapping_detail=mapping_checks(actions,browser);checks.update(mapping)
    interval,interval_detail=interval_collision_checks(samples,boundaries,events,input_lifetime_ns=timing.input_ns);checks.update(interval)
    axes,axis_detail=body_axis_checks(samples,markers,proofs,mapped_times,course);checks.update(axes)
    witness,witness_detail=witness_checks(samples,actions,browser,proofs,video_lifetime_ns=timing.video_ns);checks.update(witness)
    media,media_detail=media_checks(browser,markers);checks.update(media)
    lifecycle,lifecycle_detail=lifecycle_checks(samples,actions,browser,markers,plant,body,dynamics,relative);checks.update(lifecycle)
    bound_inputs={str(p):digest(p) for p in original_files}
    if any(input_stats[p]!=(p.stat().st_size,p.stat().st_mtime_ns) for p in original_files):raise ValueError('original_inputs_changed_during_readback')
    report=dict(bound_input_files=bound_inputs,mapping=mapping_detail,interval_collision=interval_detail,signed_axes=axis_detail,witness=witness_detail,media=media_detail,lifecycle=lifecycle_detail,schema='minimal-normal-original-components-v1',verdict=check_status(checks)+' scoped components',g1_admission=False,checks={k:None if v is None else bool(v) for k,v in checks.items()},arms=arms,inventory=inventory,reader_sha256=digest(__file__),course_sha256=digest(course_path),scope=__doc__,remaining_obligations=['Independent complete owner timing/CPU pacing, selected pair/exclusion declaration and changed fault probes','Exact original capture/input/state freshness/registration, media pixel detail, stereo assignment and startup supplements','Owned teardown, diagnostic queue/loss and exact native transport/ingress accounting supplements','Every other applicable original248 assertion with exact current or reviewed reuse evidence'])
    return report,interval_details


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);p.add_argument('--candidate',type=Path,required=True);p.add_argument('--course',type=Path,required=True);p.add_argument('--browser',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    try:report,intervals=analyze(a.directory,a.candidate,a.course,a.browser)
    except (ValueError,KeyError,FileNotFoundError) as e:
        report=dict(schema='minimal-normal-original-components-v1',verdict='Incomplete',g1_admission=False,error=str(e));intervals={}
    with a.output.open('x') as f:json.dump(report,f,indent=2);f.write('\n')
    with gzip.open(str(a.output)+'.intervals.json.gz','xt') as f:json.dump(intervals,f,separators=(',',':'));f.write('\n')
    print(json.dumps(dict(verdict=report['verdict'],failed=[k for k,v in report.get('checks',{}).items() if not v],error=report.get('error'))));return int(report['verdict']!='Pass scoped components')

if __name__=='__main__':raise SystemExit(main())
