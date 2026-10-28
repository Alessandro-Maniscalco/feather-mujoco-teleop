"""Independent numerical readback of the declared synthetic T21 course."""
import numpy as np
from streaming_oracles import _continuity

CADENCE_APPROVAL='60a5eb5deff53f31cd1259ca78bd5d0b53873d4d4c3658fdb726d133609f35ef'

CRITERION = {'schema': 1, 'duration_s': 14., 'source_lifetime_ns': 200_000_000,
    'maximum_record_gap_ns': 30_000_000, 'slow_position_p95_m': .015,
    'slow_rotation_p95_rad': np.deg2rad(5).item(), 'minimum_signed_speed_m_s': .002,
    'curve_minimum_x_travel_m': .004, 'minimum_measured_rotation_rad': .005,
    'settled_position_m': .005, 'settled_rotation_rad': np.deg2rad(2).item(),
    'settled_duration_s': .5, 'stationary_source_begin_s': 6., 'arrival_deadline_s': 11.,
    'release_s': 13., 'goal_math_position_m': 1e-9, 'goal_math_rotation_rad': 1e-7}


def rotation(q):
    q=np.asarray(q,dtype=float)
    if q.shape!=(4,) or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1)>1e-6:
        raise ValueError('qualified unit quaternion required')
    v=q[:3];w=q[3]
    cross=np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0.]])
    return (w*w-v@v)*np.eye(3)+2*np.outer(v,v)+2*w*cross


def angle(a,b):
    return float(np.arccos(np.clip((np.trace(a@b.T)-1)/2,-1,1)))


def _expected(seconds, anchor, anchor_rotation):
    # Analytic source-time formula, independent of controller_course and
    # GrabMapping. Trial calibration is identity and translation gain is2.
    if seconds<2:x,z,yaw=0.,.004*seconds,0.
    elif seconds<4:
        phase=(seconds-2)*np.pi/2
        x,z,yaw=.004*(1-np.cos(phase)),.008+.004*np.sin(phase),.05*np.sin(phase)
    elif seconds<6:x,z,yaw=.008-.004*(seconds-4),.008,0.
    else:x,z,yaw=0.,.008,0.
    c,s=np.cos(yaw),np.sin(yaw)
    rz=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
    return anchor+np.array([x,0,z]),rz@anchor_rotation


def _run_span(rows, predicate):
    first=None;best=0.;ending=None
    for row in rows:
        if predicate(row):
            if first is None:first=row['time_ns']
            span=(row['time_ns']-first)/1e9
            if span>best:best=span;ending=row['time_ns']
        else:first=None
    return best,ending


def course_criteria(profile,period_ns):
    approved_30ms=(period_ns==30_000_000 and profile.get('owner_period_approval_sha256')==
        '3638389e39567a41ab8845adcef13e5ee505025e6a20942326458f22e08449c6')
    if type(period_ns) is not int or period_ns!=20_000_000 and not approved_30ms:
        raise ValueError('explicit approved course owner period required')
    # Preserve the original ten-second observation coverage and one-period
    # plus10ms cadence allowance at the newly approved period.
    from teleop_v2.timing_policy import timing_limits,REVISION
    timing=timing_limits({'executor_period_s':period_ns/1e9,'physics_period_s':.002,**profile})
    return {**CRITERION,'maximum_record_gap_ns':timing['start_gap_ns'] if timing['separate_ceiling'] else period_ns+10_000_000,
               'legacy_acquisition_gap_limit_ns':period_ns+10_000_000,
               'owner_work_revision_sha256':REVISION if timing['separate_ceiling'] else None,
               'minimum_course_samples':(10_000_000_000+period_ns-1)//period_ns,
               'owner_period_ns':period_ns,
               'owner_period_approval_sha256':profile.get('owner_period_approval_sha256'),
               'cadence_clock':'owner_cycle_started_ns' if approved_30ms else 'time_ns',
               'cadence_approval_sha256':CADENCE_APPROVAL if approved_30ms else None,
               'substeps_per_row':15 if approved_30ms else None}


def cadence_oracle(records,criterion,trace=None,actuator_ids=None):
    """Keep actual acquisitions and require exact row/physics correspondence."""
    acquisition=np.asarray([r['time_ns'] for r in records],dtype=np.int64)
    gaps=np.diff(acquisition)
    legacy=bool(len(acquisition)>1 and np.all((gaps>0)&(gaps<=criterion['legacy_acquisition_gap_limit_ns'])))
    evidence={'actual_acquisition_gaps_ns':gaps.tolist(),'legacy_acquisition_cadence_pass':legacy,
              'maximum_actual_acquisition_gap_ns':int(max(gaps)) if len(gaps) else None}
    if criterion['cadence_clock']=='time_ns':return {'course_record_cadence':legacy},evidence
    starts=[r.get('owner_cycle_started_ns') for r in records]
    start_valid=all(type(t) is int for t in starts)
    spacing=np.diff(starts) if start_valid else np.array([])
    checks={'course_record_cadence':bool(len(spacing)>0 and np.all((spacing>0)&(spacing<=criterion['maximum_record_gap_ns']))),
            'course_original_acquisitions_advance':bool(len(gaps)>0 and np.all(gaps>0)),
            'course_exact_substeps_per_row':False,'course_final_substep_row_binding':False}
    evidence['owner_start_gaps_ns']=spacing.tolist()
    evidence['maximum_owner_start_gap_ns']=int(max(spacing)) if len(spacing) else None
    n=len(records);steps=criterion['substeps_per_row']
    if trace is None or n<2 or trace.count!=steps*n or trace.drops!=0:return checks,evidence
    times=trace.times[:trace.count]
    if not (np.all(np.diff(times[:,1])==2_000_000) and np.all(np.diff(times[:,0])>0)):
        return checks,evidence
    # Bind each block to its actual owner interval, preventing shifted blocks
    # or an omitted row from masquerading as complete physics coverage.
    blocks=times[:,0].reshape(n,steps)
    complete=bool(start_valid and np.all(blocks[:,0]>=starts)
        and np.all(blocks[:-1,-1]<np.asarray(starts[1:])))
    checks['course_exact_substeps_per_row']=complete
    final=np.arange(steps-1,trace.count,steps)
    try:
        binding=np.array_equal(times[final,0],acquisition) and np.array_equal(
            times[final,1],[round(r['simulation_time_s']*1e9) for r in records])
        for index,key in enumerate(('position','velocity','acceleration','joint_effort')):
            binding=bool(binding and np.array_equal(trace.measured[final,index],np.asarray([r[key] for r in records])))
        forces=np.asarray([r['actuator_force'] for r in records])[:,actuator_ids]
        binding=bool(binding and np.array_equal(trace.measured[final,4],forces))
        for index,key in enumerate(('reference','reference_velocity','reference_acceleration')):
            binding=bool(binding and np.array_equal(trace.reference[final,index],np.asarray([r[key] for r in records])))
        checks['course_final_substep_row_binding']=bool(complete and binding)
    except (KeyError,IndexError,TypeError,ValueError):pass
    return checks,evidence


def motion_course_oracle(records,actions,profile,history,*,period_ns,reference_limits,substeps=None,actuator_ids=None):
    criterion=course_criteria(profile,period_ns)
    checks={};evidence={'criterion':criterion,'arms':{},'scope':__doc__}
    release=next((a['time_ns'] for a in actions if a['action']=='course-release'),None)
    checks['course_release_requested']=type(release) is int
    cadence_checks,cadence_evidence=cadence_oracle(records,criterion,substeps,actuator_ids)
    checks.update(cadence_checks);evidence['cadence']=cadence_evidence
    continuity=_continuity(records,reference_limits)
    checks['course_reference_pva_continuity']=continuity['status']=='Pass'
    evidence['reference_continuity']=continuity
    for side in ('left','right'):
        acquired=next((a for a in actions if a.get('action')=='first-grab' and a.get('channel')==side and a.get('accepted')),None)
        prefix=side+'_course_'
        if acquired is None or 'anchor' not in acquired:
            checks[prefix+'acquisition']=False;continue
        checks[prefix+'acquisition']=True
        start=acquired['time_ns'];anchor=np.asarray(acquired['anchor']['position']);anchor_rotation=rotation(acquired['anchor']['orientation'])
        rows=[r for r in records if r['time_ns']>=start and (release is None or r['time_ns']<release)
              and side in r['requested_goals']]
        math_position=[];math_angle=[];position_error=[];rotation_error=[];source=[];fresh=[];motion=[]
        for row in rows:
            goal=row['requested_goals'][side];sample=goal['sample_ns'];t=(sample-start)/1e9
            if t<0:math_position.append(float('inf'));continue
            desired,desired_rotation=_expected(t,anchor,anchor_rotation)
            measured=row['measured_wrists_base'][side]
            measured_rotation=np.asarray(measured['rotation']);goal_rotation=rotation(goal['orientation'])
            math_position.append(float(np.linalg.norm(np.asarray(goal['position'])-desired)))
            math_angle.append(angle(goal_rotation,desired_rotation))
            # The known synthetic course supplies a current-time oracle;
            # comparing only against delayed received targets would hide
            # part of the end-to-end tracking lag. Wire times stay unchanged.
            current,current_rotation=_expected((row['time_ns']-start)/1e9,anchor,anchor_rotation)
            position_error.append(float(np.linalg.norm(np.asarray(measured['position'])-current)))
            rotation_error.append(angle(measured_rotation,current_rotation));source.append(sample)
            fresh.append(0<=row['time_ns']-sample<CRITERION['source_lifetime_ns'])
            motion.append(angle(measured_rotation,anchor_rotation))
        nonvacuous=len(rows)>=criterion['minimum_course_samples'] and len(position_error)==len(rows)
        checks[prefix+'nonvacuous_trace']=nonvacuous
        if not nonvacuous:continue
        checks[prefix+'original_source_fresh_and_advancing']=bool(all(fresh) and np.all(np.diff(source)>=0) and source[-1]>source[0])
        checks[prefix+'gain_and_rotation_mapping']=max(math_position)<=CRITERION['goal_math_position_m'] and max(math_angle)<=CRITERION['goal_math_rotation_rad']
        p95=float(np.percentile(position_error,95));a95=float(np.percentile(rotation_error,95))
        checks[prefix+'slow_tracking']=p95<=CRITERION['slow_position_p95_m'] and a95<=CRITERION['slow_rotation_p95_rad']
        progress={}
        for label,lower,upper,axis,sign in [('sweep',.5,1.8,2,1),('curve',2.5,3.8,None,1),('reversal',4.5,5.8,0,-1)]:
            window=[r for r in rows if lower<=(r['time_ns']-start)/1e9<=upper]
            times=np.array([r['time_ns'] for r in window]);positions=np.array([r['measured_wrists_base'][side]['position'] for r in window])
            if len(window)>1:
                steps=np.diff(positions,axis=0);dt=np.diff(times)/1e9
                if axis is None:
                    phase=((times[1:]+times[:-1]-2*start)/2e9-2)*np.pi/2
                    tangent=np.column_stack((np.sin(phase),np.zeros_like(phase),np.cos(phase)))
                    progress_steps=np.sum(steps*tangent,axis=1)
                else:progress_steps=sign*steps[:,axis]
                speeds=progress_steps/dt
            else:speeds=np.array([]);progress_steps=np.array([])
            valid=len(window)>=25 and np.isfinite(speeds).all() and bool(np.all(speeds>=CRITERION['minimum_signed_speed_m_s']-1e-12))
            checks[prefix+label+'_measured_progress']=bool(valid)
            progress[label]={'samples':len(window),'minimum_signed_speed_m_s':float(min(speeds)) if len(speeds) else None,
                'dip_intervals':int(np.sum(speeds<CRITERION['minimum_signed_speed_m_s']-1e-12)),
                'signed_displacement_m':float(np.sum(progress_steps)) if len(positions)>1 else None}
        curve=[r['measured_wrists_base'][side]['position'][0] for r in rows if 2.1<=(r['time_ns']-start)/1e9<=3.9]
        curve_travel=0. if len(curve)<2 else float(max(curve)-min(curve))
        checks[prefix+'curve_and_rotation_exercised']=curve_travel>=CRITERION['curve_minimum_x_travel_m'] and max(motion)>=CRITERION['minimum_measured_rotation_rad']
        stationary=[]
        for row,err,angular in zip(rows,position_error,rotation_error):
            t=(row['time_ns']-start)/1e9
            if 6<=t<=11:
                stationary.append({**row,'settled':err<=CRITERION['settled_position_m'] and angular<=CRITERION['settled_rotation_rad']})
        span,at=_run_span(stationary,lambda r:r['settled'])
        checks[prefix+'measured_arrival_and_half_second_settle']=span>=CRITERION['settled_duration_s']
        sent={h['action_id']:h for h in history if h.get('kind')=='sent' and h.get('action_type')=='release' and h.get('channel')==side and release is not None and h.get('source_ns',0)>=release}
        acks=[h['ack_ns'] for h in history if h.get('kind')=='ack' and h.get('action_id') in sent and h.get('accepted') is True]
        release_ack=min(acks) if acks else None
        after=[r for r in records if release_ack is not None and r['time_ns']>=release_ack+period_ns]
        checks[prefix+'release_ack_and_no_old_pursuit']=bool(after) and all(r['modes'][side]!='pursuit' for r in after)
        indices=slice(0,7) if side=='left' else slice(7,14)
        def resting(row):
            return max(abs(np.asarray(row['velocity'])[indices]))<=profile['stationary_velocity_rad_s'] and max(abs(np.asarray(row['acceleration'])[indices]))<=profile['stationary_acceleration_rad_s2']
        rest_span,_=_run_span(after,resting)
        resting_rows=[r for r in after if resting(r)]
        drift=float(np.max(np.abs(np.asarray([r['position'][indices] for r in resting_rows])-np.asarray(resting_rows[0]['position'][indices])))) if resting_rows else float('inf')
        checks[prefix+'release_measured_hold']=rest_span>=.5 and drift<=profile['tracking_error_rad']
        evidence['arms'][side]={'samples':len(rows),'position_p95_m':p95,'rotation_p95_rad':a95,
            'goal_math_max_m':max(math_position),'goal_math_max_rad':max(math_angle),'progress':progress,
            'curve_x_travel_m':curve_travel,'maximum_measured_rotation_rad':max(motion),
            'settled_span_s':span,'settled_run_end_ns':at,'release_ack_ns':release_ack,'rest_span_s':rest_span,'hold_drift_rad':drift,
            'overshoot_z_m':float(max(r['measured_wrists_base'][side]['position'][2]-anchor[2] for r in rows)-.012)}
    return checks,evidence
