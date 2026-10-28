"""Saved full-size course math and bounded synthesis/search controls; no G1 claim."""
from dataclasses import fields
from pathlib import Path
from types import SimpleNamespace
import hashlib,json,pickle,time
import numpy as np
import pytest
import teleop_v2.body_batch as batch_module
from teleop_v2.body_configuration import BodyConfiguration
from teleop_v2.body_inputs import BodyInputPolicy
from teleop_v2.body_planning import planning_factory
from teleop_v2.model import PROJECT
from test_body_batch import _ControlledProofClock
from test_body_groups import rig,inputs

ROOT=PROJECT/'qualification/fixtures/curve-continuity-originals-v1'

@pytest.fixture(scope='module')
def saved():
    manifest=json.loads((ROOT/'manifest.json').read_text())
    raw=dict(manifest['configuration']);raw['controls']=BodyInputPolicy(**raw['controls'])
    raw['files']=tuple((str(PROJECT/'profiles'/Path(p).name),sha)for p,sha in raw['files'])
    for name in('initial_qpos','park_position','root_errors'):raw[name]=tuple(raw[name])
    cfg=BodyConfiguration(**raw);cfg.load()
    jobs={}
    for row in manifest['jobs']:
        encoded=(ROOT/row['file']).read_bytes()
        assert hashlib.sha256(encoded).hexdigest()==row['sha256']
        jobs[row['identity']]=(pickle.loads(encoded),row)
    return cfg,jobs

def normalize(value):
    if hasattr(value,'__dataclass_fields__'):
        return {f.name:normalize(getattr(value,f.name))for f in fields(value)if f.name not in('attempts','elapsed_ns')}
    if isinstance(value,dict):return {k:normalize(v)for k,v in value.items()if k!='attempts'}
    if isinstance(value,(tuple,list)):return [normalize(v)for v in value]
    if isinstance(value,np.ndarray):return normalize(value.tolist())
    return value

def planner_of(compute):
    return dict(zip(compute.__code__.co_freevars,(c.cell_contents for c in compute.__closure__)))['planner']

@pytest.mark.parametrize('identity',['bilateral:100','bilateral:213'])
def test_original_full_size_dip_jobs_keep_exact_original_coefficients_and_proof(saved,identity,monkeypatch):
    cfg,jobs=saved;job,row=jobs[identity];before=pickle.dumps(job,protocol=5)
    compute=planning_factory(cfg,'left');planner=planner_of(compute)
    # This frozen synthesis/cache witness includes historical proof metadata.
    # Keep its original proof strategy; production signed-first behavior has
    # separate whole-horizon, numerical, collision and deadline controls.
    planner.single.validator.brake_preflight_intervals=()
    # Isolate the historical candidate-order witness as well as proof order.
    # This view affects only the new acceleration-priority comparison. Actual
    # slow synthesis delegates to the original bound generator/profile.
    fast,(scale,slow)=planner.single.generators['head']
    legacy_slow=SimpleNamespace(profile=SimpleNamespace(reference_acceleration=np.inf),propose=slow.propose)
    monkeypatch.setitem(planner.single.generators,'head',(fast,(scale,legacy_slow)))
    clock=_ControlledProofClock(planner,monkeypatch)
    payload=dict(job.payload,deadline_ns=time.monotonic_ns()+500_000_000)
    result=compute(payload)
    assert result['accepted'] and len(result['plans'])>=2
    actual=json.dumps(normalize(result),sort_keys=True,separators=(',',':'),allow_nan=False)
    assert hashlib.sha256(actual.encode()).hexdigest()==row['semantic_sha256']
    assert pickle.dumps(job,protocol=5)==before
    body=cfg.load()[1]
    for plan in result['plans']:
        assert plan.certificate.accepted and len(plan.complete_body.axes)==20
        _,_,v,a,j=plan.complete_body.extrema()
        assert np.all(v<=body.motion_velocity+1e-9)
        assert np.all(a<=body.reference_acceleration+1e-9)
        assert np.all(j<=body.reference_jerk+1e-9)
        end=plan.complete_body.sample(plan.complete_body.duration)
        assert np.max(abs(end.velocity))<=1e-9 and np.max(abs(end.acceleration))<=1e-9

@pytest.mark.parametrize('identity,expired_attempts',[('bilateral:100',7),('bilateral:213',3)])
def test_shorter_proved_prefixes_reuse_only_the_same_position_synthesis(saved,identity,expired_attempts,monkeypatch):
    cfg,jobs=saved;job,_=jobs[identity]
    compute=planning_factory(cfg,'left');planner=planner_of(compute);calls={}
    for name,generators in planner.single.generators.items():
        for scale,generator in generators:
            original=generator.propose
            def record(state,target,*,name=name,scale=scale,original=original):
                calls[name,scale]=calls.get((name,scale),0)+1
                return original(state,target)
            monkeypatch.setattr(generator,'propose',record)
    clock=_ControlledProofClock(planner,monkeypatch,expired_attempts)
    result=compute(dict(job.payload,deadline_ns=time.monotonic_ns()+500_000_000))
    assert result['accepted'] and len(clock.calls)==expired_attempts+1
    assert calls['left',1.]==calls['right',1.]==1
    assert all(count==1 for count in calls.values())
    if identity=='bilateral:100':assert calls['head',1.]==calls['head',.75]==1
    assert result['plans'][0].attempts[-1]['divisor']==8
    assert all(proof.accepted for _,_,proof in clock.calls)
    # The cache belongs to this exact proposal, not the worker or a later input.
    clock.reset()
    assert compute(dict(job.payload,deadline_ns=time.monotonic_ns()+500_000_000))['accepted']
    assert calls['left',1.]==calls['right',1.]==2

@pytest.mark.parametrize('offset',[-1,0,1])
def test_position_preparation_cannot_outlive_original_absolute_deadline(saved,offset,monkeypatch):
    cfg,jobs=saved;job,_=jobs['bilateral:213']
    compute=planning_factory(cfg,'left');planner=planner_of(compute)
    now=time.monotonic_ns();deadline=now+40_000_000
    clock=SimpleNamespace(now=now,monotonic_ns=lambda:clock.now)
    monkeypatch.setattr(batch_module,'time',clock)
    generator=planner.single.generators['left'][0][1];original=generator.propose
    def preparation(state,target):
        result=original(state,target);clock.now=deadline+offset;return result
    monkeypatch.setattr(generator,'propose',preparation)
    proofs=[]
    def forbidden(*a,**kw):
        proofs.append(True)
        pytest.fail('Expired position preparation reached geometric proof')
    if offset>=0:monkeypatch.setattr(planner.single.validator,'validate_scheduled',forbidden)
    result=compute(dict(job.payload,deadline_ns=deadline))
    if offset>=0:assert not result['accepted'] and not proofs
    else:
        # The remaining proof still has the original deadline, with no renewal.
        assert all(a['deadline_ns']<=deadline for a in result.get('attempts',[]))

def test_velocity_targets_keep_duration_dependent_generation_on_every_retry(rig,monkeypatch):
    from teleop_v2.body_batch import BodyBatchPlanner,GroupTarget
    from teleop_v2.body_references import BodyReferences
    single,plant,profile,q,initial,_=rig;now=1_000_000_000
    planner=BodyBatchPlanner(single.geometry,profile)
    contexts=dict(BodyReferences(initial,profile,plant.model.identity).snapshot(now,0.).contexts)
    targets={'head':GroupTarget('position',tuple(float(v)for v in(initial.position[14:16]+[.1,-.1])),.17),
        'torso':GroupTarget('velocity',(.01,),.17)}
    original=batch_module.rate_components;durations=[]
    def rates(generator,state,values,duration):
        durations.append(duration);return original(generator,state,values,duration)
    monkeypatch.setattr(batch_module,'rate_components',rates)
    clock=_ControlledProofClock(planner,monkeypatch,2)
    result=planner.propose(contexts,targets,q,submitted_ns=now,delay_s=0.,deadline_ns=now+500_000_000)
    assert result and durations==[.17,.17,.085]
    assert len(clock.calls)==3 and all(proof.accepted for _,_,proof in clock.calls)

@pytest.mark.parametrize('preparation_ns,accepted',[(6_000_000,True),(16_000_000,False)])
def test_complete_proof_slice_retains_all_preparation_in_absolute_budget(saved,preparation_ns,accepted,monkeypatch):
    cfg,jobs=saved;job,_=jobs['bilateral:213']
    compute=planning_factory(cfg,'left');planner=planner_of(compute)
    now=time.monotonic_ns();deadline=now+40_000_000
    clock=SimpleNamespace(now=now,monotonic_ns=lambda:clock.now)
    monkeypatch.setattr(batch_module,'time',clock)
    for name in('left','right'):
        generator=planner.single.generators[name][0][1];original=generator.propose
        def prepare(state,target,original=original):
            path=original(state,target);clock.now+=preparation_ns;return path
        monkeypatch.setattr(generator,'propose',prepare)
    validate=planner.single.validator.validate_scheduled;proof_deadlines=[]
    def prove(path,origin,*,deadline_ns):
        proof_deadlines.append(deadline_ns)
        proof=validate(path,origin,deadline_ns=time.monotonic_ns()+500_000_000)
        assert proof.accepted
        clock.now+=9_000_000
        return proof
    monkeypatch.setattr(planner.single.validator,'validate_scheduled',prove)
    result=compute(dict(job.payload,deadline_ns=deadline))
    assert result['accepted'] is accepted
    assert proof_deadlines[0]==min(deadline,now+2*preparation_ns+28_000_000)
    assert all(value<=deadline for value in proof_deadlines)
    if accepted:
        assert len(result['attempts'])==1
        assert result['attempts'][0]['deadline_ns']-result['attempts'][0]['started_ns']==28_000_000
    else:assert 'plans' not in result


def test_current_high_acceleration_head_priority_keeps_real_complete_proof_and_limits(saved,monkeypatch):
    cfg,jobs=saved;job,_=jobs['bilateral:100'];before=pickle.dumps(job,protocol=5)
    compute=planning_factory(cfg,'left');planner=planner_of(compute)
    slow=planner.single.generators['head'][1][1];propose=slow.propose;origins=[]
    def observe(state,target):
        origins.append(state.acceleration.copy());return propose(state,target)
    monkeypatch.setattr(slow,'propose',observe)
    clock=_ControlledProofClock(planner,monkeypatch)
    result=compute(dict(job.payload,deadline_ns=time.monotonic_ns()+500_000_000))
    assert result['accepted'] and result['plans'][0].attempts[0]['head_velocity_scale']==.75
    assert origins and np.any(abs(origins[0])>slow.profile.reference_acceleration+1e-10)
    assert pickle.dumps(job,protocol=5)==before
    body=cfg.load()[1]
    for plan in result['plans']:
        assert plan.certificate.accepted and len(plan.complete_body.axes)==20
        _,_,v,a,j=plan.complete_body.extrema()
        assert np.all(v<=body.motion_velocity+1e-9)
        assert np.all(a<=body.reference_acceleration+1e-9)
        assert np.all(j<=body.reference_jerk+1e-9)
        end=plan.complete_body.sample(plan.complete_body.duration)
        assert np.max(abs(end.velocity))<=1e-9 and np.max(abs(end.acceleration))<=1e-9
