"""Independent complete-cycle timing and integer CPU-credit audit of originals."""
from pathlib import Path
import argparse,hashlib,json,pickle,sys
import numpy as np
RATE=900_000;SCALE=1_000_000;CAP=5_000_000*SCALE;PERIOD=40_000_000

def need(v,m):
    if not v:raise ValueError(m)

def audit_pacing(rows,final_tail,profile=None):
    """Recompute work and publication credit, including original thread counters.

    Pacing is evidence, never authority. As in the archived CPU reader, sustained
    share is judged at reserved starts, including at most the finite5ms credit.
    """
    from teleop_v2.timing_policy import timing_limits
    budget=65_000_000 if profile is None else timing_limits(profile)['start_gap_ns']
    need(bool(rows),'complete cycles required');credit=CAP;previous=None;used=0;origin=rows[0]['loop_started_ns'];errors=[]
    for i,r in enumerate(rows):
        try:
            a,b=r['loop_started_ns'],r['loop_completed_ns'];startcpu,endcpu=r['thread_cpu_at_start_ns'],r['thread_cpu_at_complete_ns'];cpu=r['loop_thread_cpu_ns'];p=r['pacing']
            need(all(type(x)is int and x>=0 for x in(a,b,startcpu,endcpu,cpu))and b>=a and endcpu>=startcpu,'original integer counters')
            carried=0 if previous is None else startcpu-previous['thread_cpu_ns']
            need(carried>=0 and r['carried_tail_cpu_ns']==carried and r['loop_measured_thread_cpu_ns']==endcpu-startcpu and cpu==endcpu-startcpu+carried,'complete original CPU including carry')
            if previous is not None:
                need(a>=previous['next_start_ns'] and r['loop_start_gap_ns']==a-rows[i-1]['loop_started_ns'],'no catch-up/start binding')
                credit=min(CAP,credit+(a-previous['observed_ns'])*RATE)
            else:need(r['loop_start_gap_ns']is None,'first original start')
            credit=min(CAP,credit+(b-a)*RATE-cpu*SCALE);wait=max(0,(-credit+RATE-1)//RATE);next_start=max(a+PERIOD,b+wait)
            need(p['pacing_policy']=='cpu_reserve_burst_without_catchup_v2'and p['cpu_burst_ns']==5_000_000,'selected CPU policy')
            need((p['started_ns'],p['completed_ns'],p['thread_cpu_ns'],p['work_ns'])==(a,b,cpu,b-a),'exact original work binding')
            need(p['cpu_credit_after_work_units']==credit and p['reserve_wait_ns']==wait and p['next_start_ns']==next_start and p['cpu_reserve_interval_ns']==(cpu*SCALE+RATE-1)//RATE,'integer work-credit accounting')
            tail=rows[i+1]['previous_wait']if i+1<len(rows)else final_tail
            need(tail['observed_ns']>=b and tail['thread_cpu_ns']>=endcpu and tail['publication_tail_cpu_ns']==tail['thread_cpu_ns']-endcpu,'original publication tail counters')
            credit=min(CAP,credit+(tail['observed_ns']-b)*RATE-tail['publication_tail_cpu_ns']*SCALE)
            needed=max(0,(-credit+RATE-1)//RATE);reserved=max(next_start,tail['observed_ns']+needed)
            need(tail['cpu_credit_units']==credit and tail['next_start_ns']==reserved,'integer publication-credit accounting')
            need(p['capacity_exceeded']==(next_start-a>budget)and tail['capacity_exceeded']==(reserved-a>budget),'raw selected capacity binding')
            used+=cpu+tail['publication_tail_cpu_ns'];need(used*SCALE<=RATE*(reserved-origin)+CAP,'sustained CPU bound at reserved starts')
            previous=tail
        except(KeyError,TypeError,ValueError)as e:errors.append(dict(cycle=i,reason=str(e)));break
    return dict(checked_cycles=len(rows)if not errors else errors[0]['cycle']+1,original_integer_accounting=not errors,errors=errors,total_thread_cpu_ns=used,scope='90percent at reserved starts, finite5ms credit, no catch-up; publication/carry included. No optical or hard realtime claim.')

def stats(a):
    a=np.asarray(a,dtype=float);need(len(a)>0,'nonempty measured scope');return dict(count=len(a),p50_ms=float(np.percentile(a,50)/1e6),p99_ms=float(np.percentile(a,99)/1e6),max_ms=float(np.max(a)/1e6))

def read(runtime,candidate):
    runtime=Path(runtime);candidate=Path(candidate);sys.path.insert(0,str(candidate/'src'))
    from runtime import configuration
    from teleop_v2.timing_policy import timing_limits
    profile=configuration(candidate).load()[0].raw;limits=timing_limits(profile)
    from teleop_v2.stream_recording import read_records
    from teleop_v2.body_physics_record import dtype_for,SCHEMA
    close=json.loads((runtime/'preview-result.json').read_text());streams={};cycles=[];physics={};count=0;last=None
    for serial,sid,raw in read_records(runtime/'originals'):
        count+=1;need(serial==count,'complete record serials')
        if sid==0:
            d=pickle.loads(raw);need(d['stream']not in streams,'unique stream descriptor');streams[d['stream']]=d;continue
        need(sid in streams,'original stream descriptor')
        if streams[sid]['name']=='minimal-cycle-complete':cycles.append(pickle.loads(raw))
        if streams[sid]['metadata'].get('encoding')==SCHEMA:
            r=np.frombuffer(raw,dtype=dtype_for(30,29,23))[0];rev,stamp,sim=int(r['times'][2]),int(r['times'][0]),int(r['times'][1])
            need(last is None or(rev==last[0]+1 and stamp>last[1]and sim==last[2]+2_000_000),'advancing exact2ms originals');last=rev,stamp,sim
            passive=not bool(np.any(r['flags'][:4]))and bool(np.all(r['actuator_force']==0))and bool(np.all(abs(r['qvel'])<=.002)and np.all(abs(r['qacc'])<=.20))and bool(np.all(r['authority'][:,0]==0))
            physics[rev]=(stamp,sim,passive)
    need(len(cycles)==close['cycles']+len(close.get('shutdown_cycles',[])),'complete original cycle count')
    producer=json.loads((runtime/'originals/producer-result.json').read_text());writer=json.loads((runtime/'originals/writer-result.json').read_text())
    need(producer['dropped']==0 and producer['drained']is True and writer['error']is None and producer['offered']==producer['published']==producer['consumed']==producer['written']==writer['records']==writer['last_sequence']==count,'drained original record accounting')
    pacing=audit_pacing(cycles,close['final_pacing_tail'],profile);scopes={};fail=[];selected={'supported':[],'proved_passive':[]}
    for i,r in enumerate(cycles):
        first,final=r['first_revision'],r['final_revision'];need(final-first==20,'all20physics intervals per cycle')
        need(physics[final][0]==r['final_sample_ns']and physics[final][1]==round(r['simulation_s']*1e9),'exact final-step/row binding')
        scope='proved_passive'if all(physics[j][2]for j in range(first+1,final+1))else'supported';selected[scope].append((i,r))
    for name,rows in selected.items():
        if not rows:continue
        wall=[];cpu=[];spacing=[]
        for i,r in rows:
            tail=cycles[i+1]['previous_wait']if i+1<len(cycles)else close['final_pacing_tail'];wall.append(tail['observed_ns']-r['loop_started_ns']);cpu.append(r['loop_thread_cpu_ns']+tail['publication_tail_cpu_ns'])
            if r['loop_start_gap_ns']is not None:spacing.append(r['loop_start_gap_ns'])
        scope=dict(owner=stats([r['work_ns']for _,r in rows]),full_cycle_with_publication=stats(wall),CPU=stats(cpu),start_spacing=stats(spacing),ingress=stats([r['ingress_work_ns']for _,r in rows]),sink=stats([r['sink_work_ns']for _,r in rows]));scopes[name]=scope
        ceiling=limits['work_ns'] if name=='supported'else 100_000_000
        gap_ceiling=limits['start_gap_ns'] if name=='supported'else 100_000_000
        checks=dict(work_p99=scope['full_cycle_with_publication']['p99_ms']*1_000_000<=limits['p99_ns'] if name=='supported'else max(wall)<=100_000_000,work_max=max(wall)<=ceiling,start_max=max(spacing)<=gap_ceiling)
        fail.extend(name+':'+k for k,v in checks.items()if not v);scope['checks']=checks
    need(pacing['original_integer_accounting'],'original CPU accounting: '+str(pacing['errors']))
    gc=close['gc'];return dict(schema='minimal-complete-timing-original-v2',admission=False,scope='Complete work/publication/start and selected integer CPU policy; no optical/G1 admission.',scopes=scopes,pacing=pacing,failures=fail,pass_scoped=not fail,originals_complete=True,records=count,cycles=len(cycles),gc=dict(events=len(gc['events']),max_ms=max((e['elapsed_ns']for e in gc['events']),default=0)/1e6,complete=gc['complete']),reader_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),originals=dict(close_sha256=hashlib.sha256((runtime/'preview-result.json').read_bytes()).hexdigest(),manifest_sha256=hashlib.sha256((runtime/'qualification-manifest.json').read_bytes()).hexdigest()if(runtime/'qualification-manifest.json').is_file()else None))

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('runtime');p.add_argument('--candidate',required=True);p.add_argument('--output',required=True);a=p.parse_args()
    try:report=read(a.runtime,a.candidate)
    except Exception as e:report=dict(schema='minimal-complete-timing-original-v2',pass_scoped=False,admission=False,error=repr(e))
    with Path(a.output).open('x')as f:json.dump(report,f,indent=2);f.write('\n')
    print(json.dumps(report));return int(not report['pass_scoped'])
if __name__=='__main__':raise SystemExit(main())
