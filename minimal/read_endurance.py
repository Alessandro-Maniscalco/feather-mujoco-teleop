"""Decode the complete180s originals once; independently judge six fixed moving windows."""
from pathlib import Path
import argparse,gzip,json,pickle,sys,resource
import numpy as np
import qualify_record as normal
import route_endurance as pins
import route_qualification as route
from moving_endurance import validate_course,WINDOWS


def originals(directory):
    from teleop_v2.stream_recording import read_records
    from teleop_v2.body_physics_record import SCHEMA,decode
    streams={};samples=[];actions=[];events=[];boundaries=[];cycles=[];count=0
    for serial,sid,raw in read_records(Path(directory)/'originals'):
        count+=1;pins.need(serial==count,'complete original serials')
        if sid==0:
            d=pickle.loads(raw);pins.need(d['stream']not in streams,'unique stream descriptor');streams[d['stream']]=d;continue
        pins.need(sid in streams,'original stream descriptor')
        d=streams[sid]
        if d['metadata'].get('encoding')==SCHEMA:samples.append(decode(raw))
        elif d['name']=='browser-actions':actions.append(pickle.loads(raw))
        elif d['name']=='runtime-events':events.append(pickle.loads(raw))
        elif d['name']=='minimal-cycle-complete':cycles.append(pickle.loads(raw))
        elif d['name']=='minimal-interval-boundaries':
            pins.need(len(raw)==40,'exact boundary bytes');boundaries.append(np.frombuffer(raw,dtype='<i8').copy())
    producer=json.loads((Path(directory)/'originals/producer-result.json').read_text());writer=json.loads((Path(directory)/'originals/writer-result.json').read_text())
    pins.need(producer['dropped']==0 and producer['drained'] is True and writer['error'] is None and producer['offered']==producer['published']==producer['consumed']==producer['written']==writer['records']==writer['last_sequence']==count,'complete original drain')
    pins.need(samples and cycles,'nonvacuous full physics/cycle originals')
    return samples,actions,events,boundaries,cycles,dict(records=count,physics_steps=len(samples),cycles=len(cycles))


def timing_checks(cycles,samples,close,profile=None):
    import timing_record
    from teleop_v2.timing_policy import timing_limits
    limits=timing_limits(profile) if profile is not None else dict(work_ns=65_000_000,p99_ns=50_000_000,start_gap_ns=65_000_000)
    pacing=timing_record.audit_pacing(cycles,close['final_pacing_tail'],profile);checks=dict(original_integer_CPU_credit=pacing['original_integer_accounting'],complete_cycle_count=len(cycles)==close['cycles']+len(close.get('shutdown_cycles',[])))
    byrev={r['physics_revision']:r for r in samples};supported=[];passive=[];binding=[]
    for i,row in enumerate(cycles):
        first,final=row['first_revision'],row['final_revision'];data=[byrev.get(j)for j in range(first+1,final+1)]
        okay=final-first==20 and all(r is not None for r in data) and byrev[final]['original_ns']==row['final_sample_ns'] and byrev[final]['simulation_time_ns']==round(row['simulation_s']*1e9);binding.append(okay)
        if not okay:continue
        proved=all(not any(r['flags'][k]for k in ('acquired_support_enabled','owner_support_enabled','operator_enabled','stop_latched')) and np.all(r['actuator_force']==0) and np.all(abs(r['qvel'])<=.002) and np.all(abs(r['qacc'])<=.20) and all(a['mode']=='hold'for a in r['authority'])for r in data)
        tail=cycles[i+1]['previous_wait']if i+1<len(cycles)else close['final_pacing_tail'];work=tail['observed_ns']-row['loop_started_ns'];gap=row['loop_start_gap_ns']
        (passive if proved else supported).append((work,gap))
    checks['exact_twenty_step_cycle_binding']=bool(binding and all(binding))
    checks['supported_work_p99_50ms_max'+str(limits['work_ns']//1_000_000)+'ms']=bool(supported and np.quantile([r[0]for r in supported],.99)<=limits['p99_ns'] and max(r[0]for r in supported)<=limits['work_ns'])
    checks['supported_start_spacing'+str(limits['start_gap_ns']//1_000_000)+'ms']=bool(supported and all(g is None or g<=limits['start_gap_ns'] for _,g in supported))
    checks['proved_passive_work_start100ms']=all(w<=100_000_000 and(g is None or g<=100_000_000)for w,g in passive)
    return checks,dict(pacing=pacing,supported_cycles=len(supported),proved_passive_cycles=len(passive))


def continuity(intervals,course,side,window):
    source,speed,ready=normal.demand_curve(course,side);eligible=bad=longest=run=0;details=[];begin,end=window
    for interval in intervals:
        lo,hi=interval['source_time_bounds_s'];duration=interval['wall_ns'];indices=np.flatnonzero((source[:-1]<hi)&(source[1:]>lo))
        allowed=bool(len(indices) and begin<=lo<=hi<=end and ready[indices].all());minimum=float(min(speed[indices]))if allowed else None;poor=allowed and interval['measured_wall_speed_m_s']<.2*minimum
        if allowed:eligible+=duration
        if poor:bad+=duration;run+=duration;longest=max(longest,run)
        else:run=0
        if not(hi<begin or lo>end):details.append(dict(interval,eligible=allowed,requested_min_speed_m_s=minimum,below20pct=bool(poor)))
    checks=dict(eligible_at_least2s=eligible>=2_000_000_000,maximum_low_speed250ms=longest<=250_000_000,low_speed_fraction3pct=eligible>0 and bad<=.03*eligible)
    return dict(checks=checks,eligible_ns=eligible,below20pct_ns=bad,longest_below20pct_ns=longest),details


def project_intent_witnesses(actions,goals):
    """Project original intent identities after the independent witness reader runs."""
    from teleop_v2.transport import decode_intent
    by_identity={(side,int(goal['sequence'])):goal for side,rows in goals.items() for goal in rows}
    projected=[];seen=set()
    for row in actions:
        if row['kind']!='intent' or not row['admitted']:continue
        wire=decode_intent(bytes.fromhex(row['raw_hex']));key=(wire.channel,int(wire.sequence));goal=by_identity.get(key)
        pins.need(goal is not None and key not in seen,'intent witness projection identity')
        seen.add(key)
        projected.append(dict(sequence=int(wire.sequence),side=wire.channel,
            source_original_ns=int(goal['source_original_ns']),source_time_ns=int(wire.source_time_ns),
            presented_ns=int(wire.presented_ns),frame_reference=[wire.frame_epoch,int(wire.frame_id),wire.profile_hash]))
    pins.need(seen==set(by_identity),'complete intent witness projection')
    return projected


def project_collision_bindings(samples,boundaries,events):
    """Project original boundary/event keys; collision verdicts stay in the global oracle."""
    boundary_by_revision={int(b[3]):tuple(map(int,b)) for b in boundaries}
    event_by_revision={int(e['revision']):e for e in events if e.get('kind')=='minimal_collision_sample'}
    projected=[];seen=set()
    for row in samples:
        cycle=int(row['owner_cycle_index'])
        if not row['flags']['owner_support_enabled'] or cycle in seen:continue
        seen.add(cycle);revision=int(row['physics_revision']);boundary=boundary_by_revision.get(revision)
        prior=None if boundary is None else boundary[0];event=None if prior is None else event_by_revision.get(prior)
        projected.append(dict(owner_cycle_index=cycle,physics_revision=revision,
            collision_sample_revision=None if event is None else int(event['revision']),
            collision_sample_ns=None if event is None else int(event['sample_ns'])))
    return projected


def window_evidence_joins(begin,end,origin_ns,*,inputs,goals,witnesses,draws,capture_rows,
                          cycle_indexes,collision_bindings,source_identity,source_identity_ok,
                          mapping_ok,witness_ok,media_ok,collision_ok):
    """Attribute already-checked original streams to one half-open source window."""
    start=origin_ns+round(begin*1e9);stop=origin_ns+round(end*1e9)
    in_window=lambda value:start<=int(value)<stop
    acquired=[v for v in inputs if in_window(v['source_ns'])]
    acquired_ns=[int(v['source_ns']) for v in acquired]
    acquisition_ordered=bool(acquired_ns) and all(b>a for a,b in zip(acquired_ns,acquired_ns[1:]))
    goals_by_side={side:[g for g in goals[side] if in_window(g['source_original_ns'])] for side in normal.SIDES}
    witnesses_by_side={side:[w for w in witnesses if w['side']==side and w.get('source_original_ns') is not None and in_window(w['source_original_ns'])] for side in normal.SIDES}
    goal_ids={side:[(int(g['sequence']),int(g['source_original_ns'])) for g in rows] for side,rows in goals_by_side.items()}
    witness_ids={side:[(int(w['sequence']),int(w['source_original_ns'])) for w in rows] for side,rows in witnesses_by_side.items()}
    acquired_sources=set(acquired_ns)
    intent_sources={int(w['source_time_ns']) for rows in witnesses_by_side.values() for w in rows}
    control_source_join=bool(all(goal_ids[s] and goal_ids[s]==witness_ids[s] for s in normal.SIDES)
        and intent_sources.issubset(acquired_sources) and mapping_ok)
    displayed=[d for d in draws if in_window(d['finished_ns']) and d['displayed']]
    draw_ns=[int(d['finished_ns']) for d in displayed]
    draw_ordered=bool(draw_ns) and all(b>=a for a,b in zip(draw_ns,draw_ns[1:]))
    draw_keys=[normal.frame_key(d['reference']) for d in displayed]
    capture_keys={tuple(c['frame_reference']) for c in capture_rows}
    draw_capture_join=bool(displayed and all(key in capture_keys for key in draw_keys) and media_ok)
    control_rows=[w for rows in witnesses_by_side.values() for w in rows]
    frame_evidence=[]
    for w in control_rows:
        key=tuple(w['frame_reference'])
        captured=[c for c in capture_rows if tuple(c['frame_reference'])==key]
        drawn=[d for d in draws if d['displayed'] and normal.frame_key(d['reference'])==key and int(d['finished_ns'])<=int(w['presented_ns'])]
        frame_evidence.append(dict(sequence=int(w['sequence']),side=w['side'],frame_reference=list(key),
            capture_received_ns=[int(c['received_ns']) for c in captured],
            draw_finished_ns=[int(d['finished_ns']) for d in drawn]))
    control_frame_join=bool(frame_evidence and all(row['capture_received_ns'] and row['draw_finished_ns'] for row in frame_evidence)
        and witness_ok and media_ok)
    reported_frame_keys=set(draw_keys)|{tuple(row['frame_reference']) for row in frame_evidence}
    reported_captures=[dict(frame_reference=list(k),received_ns=int(c['received_ns']))
        for k in sorted(reported_frame_keys) for c in capture_rows if tuple(c['frame_reference'])==k]
    selected_cycles=set(map(int,cycle_indexes))
    collisions=[c for c in collision_bindings if int(c['owner_cycle_index']) in selected_cycles]
    collision_owners={int(c['owner_cycle_index']) for c in collisions}
    collision_ordered=bool(collisions) and all(int(b['physics_revision'])>int(a['physics_revision']) for a,b in zip(collisions,collisions[1:]))
    collision_join=bool(selected_cycles and collision_owners==selected_cycles and len(collisions)==len(selected_cycles)
        and collision_ordered and all(c['collision_sample_revision'] is not None for c in collisions) and collision_ok)
    identity_bound=bool(source_identity_ok and source_identity.get('manifest_sha256') and source_identity.get('source_files_sha256')
        and source_identity.get('course_sha256') and source_identity.get('configuration_identity') and source_identity.get('model_identity'))
    checks=dict(original_acquisition_present=acquisition_ordered,
        every_admitted_control_has_original_acquisition=control_source_join,
        displayed_media_joins_original_capture=draw_capture_join and draw_ordered,
        every_window_control_joins_presented_capture=control_frame_join,
        every_supported_cycle_joins_collision_evidence=collision_join,
        exact_source_identity_bound=identity_bound)
    evidence=dict(original_acquisitions=len(acquired),first_acquisition_ns=None if not acquired_ns else acquired_ns[0],
        last_acquisition_ns=None if not acquired_ns else acquired_ns[-1],
        admitted_controls={s:[dict(sequence=int(g['sequence']),source_original_ns=int(g['source_original_ns'])) for g in goals_by_side[s]] for s in normal.SIDES},
        witnessed_controls={s:[dict(sequence=int(w['sequence']),source_original_ns=int(w['source_original_ns']),source_time_ns=int(w['source_time_ns']),presented_ns=int(w['presented_ns']),frame_reference=list(w['frame_reference'])) for w in witnesses_by_side[s]] for s in normal.SIDES},
        displayed_draws=len(displayed),displayed_frame_references=[list(k) for k in dict.fromkeys(draw_keys)],
        control_frame_bindings=frame_evidence,
        captured_frame_references=reported_captures,
        supported_collision_cycles=[dict(owner_cycle_index=int(c['owner_cycle_index']),physics_revision=int(c['physics_revision']),
            collision_sample_revision=c['collision_sample_revision'],collision_sample_ns=c['collision_sample_ns']) for c in collisions],
        source_identity=source_identity)
    return checks,evidence


def analyze(directory,candidate,course_path,browser_directory):
    directory=Path(directory);candidate=Path(candidate).resolve();course_path=Path(course_path);sys.path[:0]=[str(candidate/'src'),str(Path(__file__).parent)]
    from runtime import configuration
    course=json.loads(course_path.read_text());validate_course(course);cfg=configuration(candidate);_,body,dynamics,_=cfg.load();plant=cfg.plant()
    files=[*sorted((directory/'originals').glob('*.tv2r')),directory/'originals/producer-result.json',directory/'originals/writer-result.json',directory/'qualification-manifest.json',directory/'preview-result.json',course_path,Path(browser_directory)/'browser-originals.jsonl.gz',Path(browser_directory)/'browser-result.json',directory.parent/'resources.jsonl.gz']
    before={str(p):(p.stat().st_size,p.stat().st_mtime_ns)for p in files};samples,actions,events,boundaries,cycles,inventory=originals(directory);browser,markers,proofs=normal.load_browser(browser_directory);goals=normal.admitted_goals(actions);close=json.loads((directory/'preview-result.json').read_text());manifest=json.loads((directory/'qualification-manifest.json').read_text())
    checks=dict(exact_source_binding=bool(manifest['source_files_sha256'])and all(normal.digest(p)==h for p,h in manifest['source_files_sha256'].items())and manifest['course_sha256']==normal.digest(course_path)and manifest['configuration_identity']==course['configuration_identity']==cfg.identity and manifest['model_identity']==course['model_identity']==plant.model.identity,original180s_duration=int(markers['motion_end']['original_ns'])-int(markers['motion_start']['original_ns'])>=180_000_000_000,close_rest_no_fault=close['rest_at_close'] is True and close['faults']==[]and close['cleanup_errors']==[]and close['evidence_incomplete'] is False)
    checks.update(normal.numeric_checks(samples,plant,body,dynamics));bound,bound_detail=normal.interval_collision_checks(samples,boundaries,events);checks.update(bound);witness,witness_detail=normal.witness_checks(samples,actions,browser,proofs);checks.update(witness);mapping,mapping_detail=normal.mapping_checks(actions,browser);checks.update(mapping);media,media_detail=normal.media_checks(browser,markers);checks.update(media);timing,timing_detail=timing_checks(cycles,samples,close,cfg.load()[0].raw);checks.update(timing)
    projected_witnesses=project_intent_witnesses(actions,goals);projected_collisions=project_collision_bindings(samples,boundaries,events)
    times=np.array([r['original_ns']for r in samples],dtype=np.int64);sim=np.array([r['simulation_time_s']for r in samples]);revision=np.array([r['physics_revision']for r in samples]);cycle=np.array([r['owner_cycle_index']for r in samples]);final=np.flatnonzero(np.r_[np.diff(cycle)!=0,True]);checks['every_original_interval_advances']=bool(np.all(np.diff(times)>0)and np.all(np.diff(revision)==1)and np.all(abs(np.diff(sim)-.002)<1e-10))
    base=np.array([r['base_world']for r in samples]);wrists=np.array([r['wrists_world']for r in samples]);rotation=base[:,3:].reshape(-1,3,3);relative=np.einsum('nji,nkj->nki',rotation,wrists[:,:,:3]-base[:,None,:3]);origin=int(markers['motion_start']['original_ns']);end_bound=normal.inverse_marker(markers['motion_end']);final=final[times[final]<=end_bound[1]+1_000_000_000];mapped=normal.map_many(times[final],proofs);bounds=(mapped-origin)/1e9
    checks['original_boundary_coverage']=bounds[0,1]<=0 and bounds[-1,0]>=180
    intervals={side:[]for side in normal.SIDES}
    for k,side in enumerate(normal.SIDES):
        for j,(a,b)in enumerate(zip(final,final[1:])):
            intervals[side].append(dict(owner_start_ns=int(times[a]),owner_end_ns=int(times[b]),wall_ns=int(times[b]-times[a]),physics_revisions=[int(revision[a]),int(revision[b])],source_time_bounds_s=[float(bounds[j,0]),float(bounds[j+1,1])],measured_wall_speed_m_s=float(np.linalg.norm(relative[b,k]-relative[a,k])/((times[b]-times[a])/1e9))))
    reports=[];all_intervals={};body_values=np.array([samples[i]['body_measured']for i in final]);vel=np.array([samples[i]['qvel']for i in final]);full_draws=[d for row in browser for d in row.get('draws',[])];full_inputs=[v for row in browser for v in row.get('samples',[])];full_captures=[c for row in browser for c in row.get('captures',[])];capture_rows=[dict(received_ns=int(c['received_ns']),frame_reference=list(normal.frame_key(c['capture']['reference']))) for c in full_captures];source_identity=dict(manifest_sha256=normal.digest(directory/'qualification-manifest.json'),source_files_sha256=manifest['source_files_sha256'],course_sha256=manifest['course_sha256'],configuration_identity=manifest['configuration_identity'],model_identity=manifest['model_identity'])
    for begin,end in WINDOWS:
        selected=(bounds[:,0]>=begin)&(bounds[:,1]<=end);ix=final[selected];window_checks={};arms={};window_details={}
        pins.need(len(ix)>=3,'every declared30s window has original measurements')
        for k,side in enumerate(normal.SIDES):
            wanted=[r['goals'][side]['position']for r in course['samples']if begin<=r['time_s']<=end];demand=float(np.linalg.norm(np.ptp(wanted,axis=0)));position=relative[ix,k];wall=np.diff(times[ix])/1e9;speed=np.linalg.norm(np.diff(position,axis=0),axis=1)/wall;span=float(np.linalg.norm(np.ptp(position,axis=0)))
            admitted=[g for g in goals[side]if begin<=(g['source_original_ns']-origin)/1e9<=end];pins.need(len(admitted)>=10,'nonvacuous source demand in every moving window');fit=normal.endpoint_fit(times[final],relative[final,k],admitted);smooth,window_details[side]=continuity(intervals[side],course,side,(begin,end))
            window_checks[side+'_excursion250mm_80pct']=span>=max(.25,.8*demand);window_checks[side+'_peak150mm_s']=bool(max(speed)>=.15);window_checks[side+'_time_above100mm_s']=float(sum(wall[speed>.1]))>1.;window_checks[side+'_fit350ms_RMS50mm']=all(v is not None and v['delay_ns']<350_000_000 and v['rms_m']<=.05 for v in fit.values());window_checks[side+'_continuity']=all(smooth['checks'].values());arms[side]=dict(excursion_m=span,requested_span_m=demand,peak_m_s=float(max(speed)),time_above100mm_s=float(sum(wall[speed>.1])),fit=fit,continuity=smooth)
        window_checks['both_head_axes_moved']=bool(np.ptp(body_values[selected,0,14])>.1 and np.ptp(body_values[selected,0,15])>.1);window_checks['base_translation_and_turn_moved']=bool(np.linalg.norm(np.ptp(base[ix,:3],axis=0))>.1 and max(abs(vel[selected,5]))>.01);window_checks['torso_up_and_down_moved']=bool(max(body_values[selected,1,16])>.001 and min(body_values[selected,1,16])<-.001)
        allowed_revisions=set(int(revision[i])for i in ix);owner_work=[];owner_gaps=[]
        for n,row in enumerate(cycles):
            if row['final_revision']not in allowed_revisions:continue
            tail=cycles[n+1]['previous_wait']if n+1<len(cycles)else close['final_pacing_tail'];owner_work.append(tail['observed_ns']-row['loop_started_ns'])
            if row['loop_start_gap_ns']is not None:owner_gaps.append(row['loop_start_gap_ns'])
        window_checks['owner_work_p9950ms_max65ms_start65ms']=bool(owner_work and owner_gaps and np.quantile(owner_work,.99)<=50_000_000 and max(owner_work)<=65_000_000 and max(owner_gaps)<=65_000_000)
        a=origin+round(begin*1e9);b=origin+round(end*1e9);distinct=[];last=None
        for d in full_draws:
            if not a<=int(d['finished_ns'])<=b or not d['displayed']:continue
            key=normal.frame_key(d['reference'])
            if key!=last:distinct.append(int(d['finished_ns']));last=key
        gaps=np.diff([a,*distinct,b]);window_checks['software22p5Hz_p99150ms_max250ms']=len(distinct)/30>=22.5 and np.quantile(gaps,.99)<=150_000_000 and max(gaps)<=250_000_000
        window_cycles={int(samples[i]['owner_cycle_index']) for i in ix if samples[i]['flags']['owner_support_enabled']}
        window_witnesses=[w for w in projected_witnesses if begin<=(int(w['source_original_ns'])-origin)/1e9<end]
        joins,join_evidence=window_evidence_joins(begin,end,origin_ns=origin,inputs=full_inputs,goals=goals,witnesses=window_witnesses,draws=full_draws,capture_rows=capture_rows,cycle_indexes=window_cycles,collision_bindings=projected_collisions,source_identity=source_identity,source_identity_ok=checks['exact_source_binding'],mapping_ok=mapping['every_admitted_controller_mapping_exact_across_X'],witness_ok=all(witness.values()),media_ok=media['every_draw_binds_original_capture'] and media['RGB640x400_dimensions'],collision_ok=bound['every_supported_cycle_measured_next_reference_snapshot'])
        window_checks.update(joins)
        reports.append(dict(window_s=[begin,end],checks=window_checks,arms=arms,software_frames=len(distinct),evidence_joins=join_evidence));all_intervals[str(begin)]=window_details
    checks['six_declared_windows_pass']=len(reports)==6 and all(all(v['checks'].values())for v in reports)
    # Existing lifecycle oracle remains independently applicable to this single episode.
    lifecycle,lifecycle_detail=normal.lifecycle_checks(samples,actions,browser,markers,plant,body,dynamics,relative);checks.update(lifecycle)
    with gzip.open(directory.parent/'resources.jsonl.gz','rt')as f:resources=[json.loads(line)for line in f]
    start_bound=normal.inverse_marker(markers['motion_start']);resource_window=[r for r in resources if start_bound[0]<=r['original_ns']<=end_bound[1]];limits=course['resource_bounds']
    checks['bounded_resource_originals']=bool(len(resource_window)>=178 and all(0<r['count']<=limits['max_processes'] and 0<r['threads']<=limits['max_threads'] and 0<r['rss_bytes']<=limits['max_rss_bytes']for r in resource_window) and all(b['original_ns']>a['original_ns']for a,b in zip(resources,resources[1:])) and resource_window[-1]['original_ns']-resource_window[0]['original_ns']>=178_000_000_000 and max(b['original_ns']-a['original_ns']for a,b in zip(resource_window,resource_window[1:]))<=2_000_000_000)
    warm=[r for r in resource_window if r['original_ns']>=start_bound[1]+30_000_000_000];checks['resource_process_count_stable_after_warmup']=bool(warm and len({r['count']for r in warm})==1)
    resource_summary=dict(samples=len(resource_window),maximum_rss_bytes=max((r['rss_bytes']for r in resource_window),default=0),maximum_processes=max((r['count']for r in resource_window),default=0),maximum_threads=max((r['threads']for r in resource_window),default=0),first_rss_bytes=None if not resource_window else resource_window[0]['rss_bytes'],last_rss_bytes=None if not resource_window else resource_window[-1]['rss_bytes'],scope='Original bounded180s resource observations; no two-hour leak-stability qualification.')
    cleanup=route.cleanup_originals(directory);bound_files={str(p):normal.digest(p)for p in files};pins.need(all(before[str(p)]==(p.stat().st_size,p.stat().st_mtime_ns)for p in files),'original evidence changed during readback')
    return dict(schema='minimal-moving-original-readback-v1',passed=all(checks.values()),checks={k:bool(v)for k,v in checks.items()},windows=reports,inventory=inventory,resources=resource_summary,timing=timing_detail,media=media_detail,lifecycle=lifecycle_detail,mapping=mapping_detail,witness=witness_detail,interval_collision=bound_detail,cleanup=cleanup,bound_input_files=bound_files,reader=pins.reference(__file__),admission=False,g4='Incomplete:180s diagnostic cannot substitute historical2h/100freshgrabs perarm/50recoveries',peak_rss_bytes=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss*1024),all_intervals


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory');p.add_argument('--candidate',required=True);p.add_argument('--course',required=True);p.add_argument('--browser',required=True);p.add_argument('--output',required=True);a=p.parse_args();resource.setrlimit(resource.RLIMIT_AS,(3*1024**3,3*1024**3))
    try:report,intervals=analyze(a.directory,a.candidate,a.course,a.browser)
    except Exception as error:report=dict(schema='minimal-moving-original-readback-v1',passed=False,error=repr(error),admission=False);intervals={}
    route.write(a.output,report)
    with gzip.open(str(a.output)+'.intervals.json.gz','xt',compresslevel=1)as f:json.dump(intervals,f,separators=(',',':'))
    print(json.dumps(dict(passed=report['passed'],failed=[k for k,v in report.get('checks',{}).items()if not v],error=report.get('error'))));return int(not report['passed'])
if __name__=='__main__':raise SystemExit(main())
