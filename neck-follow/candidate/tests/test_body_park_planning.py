"""Actual saved park jobs retain complete proof under bounded slow-head-first search."""
from dataclasses import replace
import sys,json,pickle,time,hashlib
import numpy as np,pytest
from teleop_v2.model import PROJECT
from teleop_v2.body_planning import planning_factory
sys.path.insert(0,str(PROJECT.parents[1]/'operator-app'))
from body_entry import load_configuration


@pytest.mark.parametrize('identity',('park:435','park:441'))
@pytest.mark.parametrize('cycles',(2,4))
def test_saved_body_worker_park_jobs_keep_original_identity_and_all_limits(identity,cycles):
    root=PROJECT/'qualification/fixtures';index=json.loads((root/'body-park-planning-jobs-v1.json').read_text());entry=index['jobs'][identity]
    raw=(root/entry['file']).read_bytes();assert hashlib.sha256(raw).hexdigest()==entry['sha256']
    cp=root/index['configuration'];assert hashlib.sha256(cp.read_bytes()).hexdigest()==index['configuration_sha256']
    record=json.loads(cp.read_text());cfg=replace(load_configuration(cp,record['files'][0][0]),park_activation_cycles=cycles)
    job=pickle.loads(raw);original=pickle.dumps(job,protocol=5);compute=planning_factory(cfg,'body')
    payload=dict(job.payload);payload['deadline_ns']=time.monotonic_ns()+500_000_000
    result=compute(payload);assert result['accepted'],result
    assert original==pickle.dumps(job,protocol=5)
    plans=result['plans'];assert {p.group for p in plans}=={'left','right','head','torso'}
    assert result['attempts'][0]['head_velocity_scale']==(.75 if cycles==4 else 1.)
    assert all(a['started_ns']<=a['generation_finished_ns']<=a['finished_ns']and a['proof_queries']>=0 for a in result['attempts'])
    assert all(p.certificate.accepted and p.certificate==plans[0].certificate for p in plans)
    body=cfg.load()[1];whole=plans[0].complete_body
    low,high,v,a,j=whole.extrema()
    assert np.all(v<=body.motion_velocity+1e-9)
    assert np.all(a<=body.reference_acceleration+1e-9)and np.all(j<=body.reference_jerk+1e-9)
    assert np.all(low>=body.lower)and np.all(high<=body.upper)
    assert all(p.ordinary.duration<=.2 for p in plans)


def _saved_park_compute(cycles):
    root=PROJECT/'qualification/fixtures'
    index=json.loads((root/'body-park-planning-jobs-v1.json').read_text())
    entry=index['jobs']['park:435'];raw=(root/entry['file']).read_bytes()
    assert hashlib.sha256(raw).hexdigest()==entry['sha256']
    cp=root/index['configuration']
    assert hashlib.sha256(cp.read_bytes()).hexdigest()==index['configuration_sha256']
    record=json.loads(cp.read_text())
    cfg=replace(load_configuration(cp,record['files'][0][0]),park_activation_cycles=cycles)
    assert cfg.load()[1].executor_period_s==.03
    return pickle.loads(raw),planning_factory(cfg,'body')


@pytest.mark.parametrize('cycles',(2,4))
@pytest.mark.parametrize('stage',('preparation','construction'))
def test_local_park_finite_delay_hits_the_real_stage_without_extending_job_deadline(monkeypatch,record_property,cycles,stage):
    from teleop_v2.motion import MotionGenerator
    import teleop_v2.body_batch as batch_module
    job,compute=_saved_park_compute(cycles);original=pickle.dumps(job,protocol=5)
    hits=[]
    def delayed(function,*args,**kwargs):
        started=time.monotonic_ns();result=function(*args,**kwargs);time.sleep(.004)
        hits.append((started,time.monotonic_ns()));return result
    if stage=='preparation':
        propose=MotionGenerator.propose
        monkeypatch.setattr(MotionGenerator,'propose',lambda *a,**kw:delayed(propose,*a,**kw))
    else:
        finite_interval=batch_module.finite_interval
        monkeypatch.setattr(batch_module,'finite_interval',lambda *a,**kw:delayed(finite_interval,*a,**kw))
    payload=dict(job.payload);deadline=time.monotonic_ns()+120_000_000;payload['deadline_ns']=deadline
    result=compute(payload)
    record_property('fault_trace',json.dumps(dict(stage=stage,cycles=cycles,hits=hits,deadline_ns=deadline,accepted=result['accepted'],attempts=result['attempts'])))
    assert len(hits)>=4 and all(end-start>=4_000_000 for start,end in hits)
    assert result['accepted'] is (stage=='preparation' or cycles==4),result
    assert original==pickle.dumps(job,protocol=5) and payload['deadline_ns']==deadline
    attempts=result['attempts'];first=attempts[0]
    assert all(a['started_ns']<=a['generation_finished_ns']<=a['finished_ns'] and
        a['deadline_ns']<=deadline for a in attempts)
    if stage=='preparation':
        # Reusable position synthesis is job work, before the attempt timer.
        assert sum(end-start for start,end in hits if end<=first['started_ns'])>=16_000_000
    else:
        # Prefix construction still runs inside every attempt, including retries.
        assert first['generation_finished_ns']-first['started_ns']>=16_000_000
        if cycles==2:
            assert first['proof_queries']==0
            assert all(a['reason']=='validation_deadline' for a in attempts)
    if result['accepted']:
        assert time.monotonic_ns()<deadline
        assert attempts[-1]['proof_queries']>0
        assert all(p.certificate.accepted for p in result['plans'])
    else:assert 'plans' not in result
    # Historical saved30ms fixture:12ms prefix+proof; park4:24ms after generation.
    assert first['deadline_ns']==min(deadline,
        first['generation_finished_ns']+24_000_000 if cycles==4 else first['started_ns']+12_000_000)


@pytest.mark.parametrize('cycles',(2,4))
@pytest.mark.parametrize('stage',('preparation','construction','proof'))
def test_local_park_real_stage_stall_cannot_renew_original120ms_deadline(monkeypatch,record_property,cycles,stage):
    from teleop_v2.motion import MotionGenerator
    import teleop_v2.body_batch as batch_module
    job,compute=_saved_park_compute(cycles);original=pickle.dumps(job,protocol=5)
    planner=dict(zip(compute.__code__.co_freevars,(c.cell_contents for c in compute.__closure__)))['planner']
    hits=[];proofs=[]
    def stalled(function,*args,**kwargs):
        result=function(*args,**kwargs)
        if not hits:
            start=time.monotonic_ns();time.sleep(.125);hits.append((start,time.monotonic_ns()))
        return result
    if stage=='preparation':
        propose=MotionGenerator.propose
        monkeypatch.setattr(MotionGenerator,'propose',lambda *a,**kw:stalled(propose,*a,**kw))
    elif stage=='construction':
        finite_interval=batch_module.finite_interval
        monkeypatch.setattr(batch_module,'finite_interval',lambda *a,**kw:stalled(finite_interval,*a,**kw))
    else:
        validate=planner.single.validator.validate_scheduled
        def proof(*a,**kw):
            result=stalled(validate,*a,**kw);proofs.append(result);return result
        monkeypatch.setattr(planner.single.validator,'validate_scheduled',proof)
    deadline=time.monotonic_ns()+120_000_000;payload=dict(job.payload,deadline_ns=deadline)
    result=compute(payload)
    record_property('fault_trace',json.dumps(dict(stage=stage,cycles=cycles,hits=hits,deadline_ns=deadline,accepted=result['accepted'],attempts=result.get('attempts',[]),proof_reasons=[p.reason for p in proofs])))
    assert len(hits)==1 and hits[0][1]-hits[0][0]>=125_000_000
    assert not result['accepted'] and 'plans' not in result
    assert original==pickle.dumps(job,protocol=5) and payload['deadline_ns']==deadline
    assert all(a['deadline_ns']<=deadline for a in result.get('attempts',[]))
    if stage=='proof':
        assert len(proofs)==len(result['attempts'])==1
        assert result['attempts'][0]['finished_ns']>=deadline
        assert result['attempts'][0]['reason']=='validation_deadline'
    if stage=='preparation':assert not result.get('attempts')


@pytest.mark.parametrize('cycles',(2,4))
@pytest.mark.parametrize('stage',('preparation','construction','proof'))
@pytest.mark.parametrize('offset',(-1,0,1))
def test_local_park_original_deadline_is_strict_at_each_real_stage(monkeypatch,record_property,cycles,stage,offset):
    """Exact boundary logic with real bounded geometry; not realtime evidence."""
    from types import SimpleNamespace
    from teleop_v2.motion import MotionGenerator
    import teleop_v2.body_batch as batch_module
    job,compute=_saved_park_compute(cycles);original=pickle.dumps(job,protocol=5)
    planner=dict(zip(compute.__code__.co_freevars,(c.cell_contents for c in compute.__closure__)))['planner']
    now=time.monotonic_ns();deadline=now+120_000_000
    clock=SimpleNamespace(now=now,monotonic_ns=lambda:clock.now)
    monkeypatch.setattr(batch_module,'time',clock)
    hits=[];proofs=[]
    def boundary(function,*args,**kwargs):
        result=function(*args,**kwargs)
        if not hits:clock.now=deadline+offset;hits.append(clock.now)
        return result
    if stage=='preparation':
        propose=MotionGenerator.propose
        monkeypatch.setattr(MotionGenerator,'propose',lambda *a,**kw:boundary(propose,*a,**kw))
    elif stage=='construction':
        finite_interval=batch_module.finite_interval
        monkeypatch.setattr(batch_module,'finite_interval',lambda *a,**kw:boundary(finite_interval,*a,**kw))
    validate=planner.single.validator.validate_scheduled
    def prove(path,origin,*,deadline_ns):
        # The real complete proof gets an independent finite component allowance.
        # Only the planner's observed completion time is placed at the boundary.
        proof=validate(path,origin,deadline_ns=time.monotonic_ns()+500_000_000)
        assert proof.reason!='validation_deadline'
        proofs.append(proof)
        if stage=='proof' and not hits:clock.now=deadline+offset;hits.append(clock.now)
        return proof
    monkeypatch.setattr(planner.single.validator,'validate_scheduled',prove)
    payload=dict(job.payload,deadline_ns=deadline);result=compute(payload)
    record_property('fault_trace',json.dumps(dict(stage=stage,cycles=cycles,offset_ns=offset,hits=hits,deadline_ns=deadline,accepted=result['accepted'],attempts=result.get('attempts',[]),proof_accepted=[p.accepted for p in proofs])))
    assert hits==[deadline+offset]
    assert result['accepted'] is (offset<0),result
    assert original==pickle.dumps(job,protocol=5) and payload['deadline_ns']==deadline
    assert all(a['deadline_ns']<=deadline for a in result.get('attempts',[]))
    if offset<0:
        assert proofs and any(proof.accepted for proof in proofs)
        assert result['attempts'][-1]['finished_ns']==deadline-1
    else:
        assert 'plans' not in result
        if stage=='preparation':assert not proofs and not result['attempts']
        else:assert result['attempts'][-1]['reason']=='validation_deadline'
