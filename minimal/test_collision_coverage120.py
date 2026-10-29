"""Selected120ms pure replay; no model, worker/owner process or live probe."""
from dataclasses import asdict,replace
from pathlib import Path
from types import SimpleNamespace as NS
import copy,hashlib,json
import numpy as np
import pytest
from collision import CollisionResult
from collision_monitor import CollisionMonitor,MAX_AGE_NS
from teleop_v2.workers import Result
from rhoda_readback import async_collision_checks
from read_g4_campaign import CampaignReader

class Worker:
    def __init__(self):
        self.jobs=[];self.values=[];self.ready=NS(is_set=lambda:True)
        self.health=NS(value=1);self.process=NS(is_alive=lambda:True)
        self.output_drops=NS(value=0)
    def submit(self,job):self.jobs.append(job);return True
    def poll(self):return self.values.pop(0) if self.values else None
    def close(self,*args):return dict(exit_code=0,forced=False)

def monitor(limit=None):
    worker=Worker();kw={} if limit is None else dict(max_age_ns=limit)
    return CollisionMonitor(NS(identity='config'),'model',7,worker=worker,**kw),worker

def publish(m,w,sample=1_000_000_000,revision=1):
    q=np.array([0.,0.,0.,1.,0.,0.,0.])
    assert m.submit(q,sample_ns=sample,revision=revision,simulation_s=revision*.04,now_ns=sample)
    job=w.jobs[-1]
    result=dict(snapshot=job.payload['snapshot'],model_identity='model',configuration_identity='config',
        result=asdict(CollisionResult(True,'clear','measured',margin_m=.01,elapsed_ns=10,queries=1)))
    value=Result(job.identity,job.deadline_ns,sample+1,sample+20,result,None)
    w.values.append(value);return value

def original_gate(limit=120_000_000,horizon_age=100_000_000,declared=True):
    q=np.array([0.,0.,0.,1.,0.,0.,0.]);sample=1_000_000_000
    original=dict(physics_revision=1,original_ns=sample,qpos=q,authority=[])
    row=dict(physics_revision=2,original_ns=sample+horizon_age,qpos=q,authority=[dict(mode='pursuit')])
    checked=dict(identity='epoch:1',snapshot=dict(revision=1,sample_ns=sample,
        qpos_sha256=hashlib.sha256(q.astype('<f8').tobytes()).hexdigest()),
        started_ns=sample+100,finished_ns=sample+1000,received_ns=sample+2000,
        coverage_deadline_ns=sample+limit,result=dict(accepted=True,reason='clear',snapshot='measured'))
    meta=dict(latest_checked=checked,monitor_epoch='epoch',first_failure=None,latched_reason=None,
        model_identity='model',configuration_identity='config')
    if declared:meta['max_coverage_age_ns']=limit
    gate=dict(first_revision=1,final_revision=2,original_ns=sample+3000,
        coverage_deadline_ns=sample+limit,
        coverage=dict(hold=False,sample_ns=sample,revision=1,coverage_deadline_ns=sample+limit,result=checked['result']),
        monitor=meta)
    return [original,row],{2:(1,sample,sample+horizon_age-2_000_000)},[gate]

def read(values):
    return async_collision_checks(*values,'model','config')

def test_selected_default_ceiling_and_existing_epoch_wait_are_separate():
    assert MAX_AGE_NS==120_000_000
    m,w=monitor();publish(m,w);c=m.poll(1_001_000_000)
    assert c.coverage_deadline_ns==1_120_000_000
    assert m.evidence()['max_coverage_age_ns']==120_000_000
    assert m.rearm_after_enable(1_002_000_000)
    assert m.coverage().epoch_establishment_deadline_ns==1_082_000_000
    assert m.poll(1_082_000_000).hold and not m.coverage().awaiting_new_epoch

@pytest.mark.parametrize('limit',[True,0,-1,120_000_001,120_000_000.0,'120000000'])
def test_monitor_rejects_invalid_or_above_selected_ceiling(limit):
    with pytest.raises(ValueError,match='bounded_collision_monitor_configuration'):monitor(limit)

@pytest.mark.parametrize('offset,held',[(-1,False),(0,True),(1,True)])
def test_monitor_strict_original120ms_horizon(offset,held):
    m,w=monitor();publish(m,w);m.poll(1_001_000_000)
    assert m.poll(1_110_000_000,horizon_ns=1_120_000_000+offset).hold is held

@pytest.mark.parametrize('offset,admitted',[(-1,True),(0,False),(1,False)])
def test_submit_uses_original120ms_not_current_receipt(offset,admitted):
    m,w=monitor();q=np.array([0.,0.,0.,1.,0.,0.,0.])
    assert m.submit(q,sample_ns=1_000_000_000,revision=1,simulation_s=.1,
        now_ns=1_120_000_000+offset) is admitted

def test_completion_and_late_receipt_cannot_renew120ms_deadline():
    m,w=monitor();r=publish(m,w);w.values[:]=[replace(r,finished_ns=1_119_000_000)]
    c=m.poll(1_120_000_000)
    assert c.hold and c.sample_ns==1_000_000_000
    assert c.coverage_deadline_ns==1_120_000_000 and c.checked_ns==1_119_000_000

def test_new_clear_after120ms_hold_never_rearms_itself():
    m,w=monitor();publish(m,w);m.poll(1_001_000_000)
    assert m.poll(1_120_000_000).hold
    publish(m,w,1_121_000_000,2);assert m.poll(1_122_000_000).hold
    assert m.rearm_after_enable(1_123_000_000)
    assert m.coverage().hold and m.coverage().coverage_deadline_ns==0

@pytest.mark.parametrize('limit',[40_000_000,80_000_000])
def test_stricter_custom_coverage_retains_its_original_epoch_wait(limit):
    m,w=monitor(limit);publish(m,w);m.poll(1_001_000_000)
    assert m.rearm_after_enable(1_002_000_000)
    assert m.coverage().epoch_establishment_deadline_ns==1_002_000_000+limit

def test_recovery_release_keeps_checker_fault_and80ms_epoch_cap():
    m,w=monitor();r=publish(m,w)
    w.values[:]=[replace(r,error='injected_checker',payload=None)]
    assert m.poll(1_001_000_000).hold
    assert not m.rearm_after_recovery_release(1_002_000_000)
    m,w=monitor();assert m.rearm_after_recovery_release(1_000_000_000)
    assert m.coverage().epoch_establishment_deadline_ns==1_080_000_000
    assert m.poll(1_080_000_000).hold and not m.coverage().awaiting_new_epoch

@pytest.mark.parametrize('limit',[80_000_000,120_000_000])
@pytest.mark.parametrize('offset,valid',[(-1,True),(0,False),(1,False)])
def test_independent_reader_half_open_declared_age(limit,offset,valid):
    values=original_gate(limit,limit+offset);accepted,detail=read(values)
    assert accepted==[valid] and detail['declared_coverage_ages_ns']==[limit]
    assert detail['coverage_age_ceiling_ns']==120_000_000

@pytest.mark.parametrize('limit',[True,0,-1,120_000_001,120_000_000.0,'120000000',None])
def test_independent_reader_refuses_invalid_or_above_ceiling_declarations(limit):
    values=original_gate();values[2][0]['monitor']['max_coverage_age_ns']=limit
    with pytest.raises(ValueError,match='bounded_original_collision_coverage_age'):read(values)

def test_absent_historical_declaration_never_infers120ms_from_deadline():
    values=original_gate(80_000_000,79_999_999,declared=False)
    accepted,detail=read(values)
    assert accepted==[True] and detail['declared_coverage_ages_ns']==[80_000_000]
    assert read(original_gate(80_000_000,80_000_000,declared=False))[0]==[False]
    assert read(original_gate(120_000_000,100_000_000,declared=False))[0]==[False]

@pytest.mark.parametrize('damage',['deadline','receipt_origin','finish_origin','sample_origin',
    'original_time','qpos','revision','epoch','hazard','hold','model'])
def test120_reader_rejects_rebasing_and_identity_or_authority_damage(damage):
    values=original_gate();rows,bounds,gates=values;g=gates[0];c=g['monitor']['latest_checked']
    if damage=='deadline':g['coverage_deadline_ns']+=1
    elif damage in ('receipt_origin','finish_origin','sample_origin'):
        origin=c['received_ns'] if damage=='receipt_origin' else c['finished_ns'] if damage=='finish_origin' else c['snapshot']['sample_ns']+1
        renewed=origin+120_000_000
        g['coverage_deadline_ns']=g['coverage']['coverage_deadline_ns']=c['coverage_deadline_ns']=renewed
    elif damage=='original_time':c['snapshot']['sample_ns']+=1
    elif damage=='qpos':rows[0]['qpos'][0]+=.01
    elif damage=='revision':c['snapshot']['revision']=3
    elif damage=='epoch':g['monitor']['monitor_epoch']='other'
    elif damage=='hazard':g['monitor']['first_failure']={'identity':'old-hazard'}
    elif damage=='hold':g['coverage']['hold']=True
    else:g['monitor']['model_identity']='other'
    assert read(values)[0]==[False]

@pytest.fixture
def original_replay_fixture():
    path=Path(__file__).with_name('g4_coverage120_v17_fixture.json')
    try:raw=path.read_text()
    except FileNotFoundError:pytest.skip('private historical collision coverage fixture not supplied')
    return json.loads(raw)

def replay_original_attempt(limit,F):
    a=F['original_attempt'];w=Worker()
    m=CollisionMonitor(NS(identity=F['configuration']),F['model'],7,worker=w,max_age_ns=limit)
    snapshot=a['snapshot'];m.epoch=a['identity'].split(':')[0]
    m.pending[a['identity']]=(snapshot['sample_ns']+limit,snapshot)
    payload=dict(snapshot=snapshot,model_identity=F['model'],configuration_identity=F['configuration'],
        result=a['result'],first_failure=None)
    w.values.append(Result(a['identity'],a['scheduler_deadline_ns'],a['started_ns'],a['finished_ns'],payload,None))
    m.poll(a['received_ns']);return m

def test_v17_original80ms_failure_stays_failed_and120_is_only_isolated_replay(original_replay_fixture):
    F=original_replay_fixture
    old=replay_original_attempt(80_000_000,F);selected=replay_original_attempt(120_000_000,F)
    original_hold=F['original_hold']['event']['now_ns']
    assert old.poll(original_hold,horizon_ns=original_hold+2_000_000).hold
    assert not selected.poll(original_hold,horizon_ns=original_hold+2_000_000).hold
    assert selected.coverage().sample_ns==old.coverage().sample_ns==2536524570515737
    assert F['original_policy_ns']==80_000_000
    r=object.__new__(CampaignReader);r.owner_checks=dict(no_owner_fault_or_collision_hold=True)
    r._event_row(copy.deepcopy(F['original_hold']))
    assert r.owner_checks['no_owner_fault_or_collision_hold'] is False

@pytest.mark.parametrize('operation',['enable','recovery'])
@pytest.mark.parametrize('offset,held',[(-1,False),(0,True),(1,True)])
def test_first_new_epoch_clear_cannot_erase_expired80ms_establishment(operation,offset,held):
    m,w=monitor();publish(m,w);m.poll(1_001_000_000)
    rearm=m.rearm_after_enable if operation=='enable' else m.rearm_after_recovery_release
    assert rearm(1_002_000_000)
    publish(m,w,1_070_000_000,2)
    c=m.poll(1_082_000_000+offset)
    assert c.hold is held
    if held:assert c.reason=='collision_coverage_unavailable'

@pytest.mark.parametrize('damage',['hazard','checker'])
def test_expired_epoch_first_clear_does_not_mask_a_prior_hazard_or_checker_failure(damage):
    m,w=monitor();publish(m,w);m.poll(1_001_000_000)
    assert m.rearm_after_enable(1_002_000_000)
    r=publish(m,w,1_070_000_000,2)
    if damage=='hazard':
        payload=dict(r.payload,result=asdict(CollisionResult(False,'collision_threshold','measured',(1,2),-.001,10,1)))
        w.values[:]=[replace(r,payload=payload)]
    else:w.values[:]=[replace(r,error='injected_checker',payload=None)]
    c=m.poll(1_082_000_001)
    assert c.hold and c.reason.startswith('collision_threshold' if damage=='hazard' else 'collision_worker_error:')
    assert not m.rearm_after_enable(1_083_000_000)

def test_late_first_clear_is_not_itself_a_fresh_enable_rearm_qualification():
    m,w=monitor();publish(m,w);m.poll(1_001_000_000)
    assert m.rearm_after_enable(1_002_000_000)
    publish(m,w,1_070_000_000,2)
    assert m.poll(1_082_000_000).hold
    assert not m.rearm_after_enable(1_083_000_000)

def test_earlier_sticky_hazard_survives_late_first_clear_and_expired_epoch():
    m,w=monitor();publish(m,w);m.poll(1_001_000_000)
    assert m.rearm_after_enable(1_002_000_000)
    first=publish(m,w,1_070_000_000,2)
    hazard=asdict(CollisionResult(False,'collision_threshold','measured',(1,2),-.001,10,1))
    failure=dict(identity=first.identity,snapshot=first.payload['snapshot'],monitor_epoch=m.epoch,
        checked_ns=first.finished_ns,result=hazard)
    current=publish(m,w,1_075_000_000,3)
    w.values[:]=[replace(current,payload=dict(current.payload,first_failure=failure))]
    c=m.poll(1_082_000_001)
    assert c.hold and c.result.accepted and c.reason=='collision_threshold'
    assert m.first_failure==failure

def test_g4_midcycle_wrapper_accepts_explicit120_prospective_copy_without_editing_old_fixture():
    if Path(__file__).with_name('g4_reader_real90_fixture.json').is_file():
        from test_read_g4_campaign import CurrentCollisionGateTests
        r,cycle=CurrentCollisionGateTests().fixture()
    else:
        # Synthetic midpoint and pursuit rows exercise the same wrapper without
        # treating a missing historical recording as a clean-clone prerequisite.
        from collections import OrderedDict
        rows,bounds,gates=original_gate(80_000_000,50_000_000);g=gates[0]
        initial,final=rows;sample=initial['original_ns']
        midpoint=dict(physics_revision=2,original_ns=sample+10_000_000,
            qpos=initial['qpos'].copy(),authority=[dict(mode='pursuit')])
        final['physics_revision']=3
        bounds={2:(1,sample,midpoint['original_ns']-2_000_000),
            3:(2,midpoint['original_ns'],final['original_ns']-2_000_000)}
        g.update(final_revision=3,collision_recovery=False)
        checked=g['monitor']['latest_checked'];g['coverage']['result']=checked['result']
        attempt=dict(checked,deadline_ns=checked['coverage_deadline_ns'])
        del attempt['coverage_deadline_ns']
        g['midcycle_checkpoints']=[dict(revision=2,step_count=1,
            sample_ns=midpoint['original_ns'],polled_ns=midpoint['original_ns']+1000,
            coverage=copy.deepcopy(g['coverage']),latest_attempt=attempt)]
        r=object.__new__(CampaignReader);r.current_cycle_rows=[midpoint,final]
        r.recent_owner=OrderedDict((x['original_ns'],x) for x in [initial,midpoint,final])
        r.boundary_by_revision=bounds;r.current_cycle_events=[g]
        r.plant=NS(model=NS(identity='model'));r.cfg=NS(identity='config')
        cycle=dict(first_revision=1,final_revision=3)
    g=r.current_cycle_events[0]
    g['monitor']['max_coverage_age_ns']=120_000_000
    g['coverage_deadline_ns']+=40_000_000
    g['coverage']['coverage_deadline_ns']+=40_000_000
    g['monitor']['latest_checked']['coverage_deadline_ns']+=40_000_000
    for checkpoint in g['midcycle_checkpoints']:
        checkpoint['coverage']['coverage_deadline_ns']+=40_000_000
        checkpoint['latest_attempt']['deadline_ns']+=40_000_000
    assert r._cycle_collision_checks(cycle)
    g['monitor']['max_coverage_age_ns']=120_000_001
    with pytest.raises(ValueError,match='bounded_original_collision_coverage_age'):
        r._cycle_collision_checks(cycle)
