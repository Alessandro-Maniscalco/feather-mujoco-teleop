"""Exact source-bound admission and partial passive/native row controls."""
import time
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest
from runtime import MinimalRuntime,configuration
from demo import Fixture
from test_runtime import CANDIDATE,rig,target
from teleop_v2.workers import Result
from native_driver import sdk

@pytest.mark.parametrize('index',range(5))
def test_loaded_artifact_identity_drift_rejected(index,monkeypatch):
    sdk.prepare();original=sdk._file_identity;path=sdk._prepared[1][index][0]
    def changed(p):
        value=original(p)
        return value[:-1]+(value[-1]+1,)if p==path else value
    monkeypatch.setattr(sdk,'_file_identity',changed)
    with pytest.raises(ValueError,match='identity_drift'):sdk.prepare()

def test_cached_prepare_does_not_rehash_and_cold_prepare_still_checks_sha(monkeypatch):
    library=sdk.prepare()
    monkeypatch.setattr(sdk,'sha',lambda p:pytest.fail('cached identity must not rehash'))
    assert sdk.prepare()is library
    monkeypatch.setattr(sdk,'_prepared',None)
    monkeypatch.setattr(sdk,'sha',lambda p:'bad-sha')
    with pytest.raises(ValueError,match='sha256'):sdk.prepare()

@pytest.mark.parametrize('trigger,expected_native',[(1,20),(2,20),(11,11),(21,1)])
def test_enable_at_any_passive_interval_keeps_exact20_originals(trigger,expected_native):
    with MinimalRuntime(configuration(CANDIDATE),workers=False)as rt:
        f=Fixture(rt)
        for _ in range(7):
            start=time.monotonic();f.health();rt.step();time.sleep(max(0,.04-(time.monotonic()-start)))
        f.health();assert f.state('y',False).accepted
        before=rt.last_observation;calls=[];acks=[];rows=[]
        def ingress(now):
            calls.append(now)
            if len(calls)==trigger:acks.append(f.state('y',True))
        def record(measured,guard,body,wheels):
            rows.append((measured.original,guard.accepted,rt.last_applied_interval.copy()))
        result=rt.step(health_ingress=ingress,sink=record)
        assert acks and acks[0].accepted,acks
        assert result['native_rows']==expected_native
        assert len(rows)==20 and result['first_revision']==before.revision and result['final_revision']==before.revision+20
        assert [o.revision for o,_,_ in rows]==list(range(before.revision+1,before.revision+21))
        assert all(okay for _,okay,_ in rows)and not rt.faults
        assert all(bound['prior_revision']==o.revision-1 and bound['prior_sample_ns']<=bound['fence_ns']<=o.sample_ns for o,_,bound in rows)
        assert all(rows[i][0].sample_ns<rows[i+1][0].sample_ns for i in range(19))
        assert abs(rows[-1][0].simulation_time_s-before.simulation_time_s-.04)<1e-10
        assert result['work_ns']>=result['ingress_work_ns']and result['ingress_calls']==len(calls)
        assert rt.supervisor.operator_enabled and rt.plant.support_enabled
        print('TRANSITION',trigger,result['work_ns'],result['thread_cpu_ns'],result['ingress_calls'],result['native_rows'])

def source_pair(rt,f,delta):
    f.acquire();left=target(rt,f,'left',.05);right=target(rt,f,'right',.05)
    old=replace(left.source,original_ns=left.source.original-110_000_000,earliest_ns=left.source.earliest_ns-110_000_000,latest_ns=left.source.latest_ns-110_000_000)
    left=replace(left,source=old);rt.arm_intents['left']=left;rt.supervisor.channels['left'].latest=left
    rt._replace('left',rt.body.state.position[:7]+np.array([.05,0,0,0,0,0,0]),old,time.monotonic_ns())
    latest=replace(left,sequence=left.sequence+1,source=replace(old,original_ns=old.original+delta,earliest_ns=old.earliest_ns+delta,latest_ns=old.latest_ns+delta))
    return left,right,latest

def test_stop_received_at_native_handoff_preserves_support_and_all_originals():
    with MinimalRuntime(configuration(CANDIDATE),workers=False)as rt:
        f=Fixture(rt)
        for _ in range(7):
            start=time.monotonic();f.health();rt.step();time.sleep(max(0,.04-(time.monotonic()-start)))
        f.health();f.state('y',False);calls=[];rows=[]
        def ingress(now):
            calls.append(now)
            if len(calls)==11:assert f.state('y',True).accepted
            if len(calls)==12:assert f.state('b',True).accepted
        result=rt.step(health_ingress=ingress,sink=lambda o,g,b,w:rows.append((o,g,b,w)))
        assert len(rows)==20 and result['native_rows']==11
        assert rt.supervisor.stop_latched and rt.plant.support_enabled and not rt.faults
        assert all(rt.body.mode(n)!='pursuit'for n in ('left','right','head','torso','steering'))


def test_submitted110ms_old_keeps_original200ms_expiry_and_fresh_peer(rig):
    rt,f=rig;old,peer,latest=source_pair(rt,f,90_100_000)
    rt.supervisor.channels['left'].latest=latest
    now=time.monotonic_ns();deadline=now+40_000_000
    payload=dict(accepted=True,target=rt.body.state.position[:7],configuration=rt.configuration.identity,model=rt.model.identity)
    class Worker:
        def poll(self):return Result('pending',deadline,now-1000,now,payload,None)
        def submit(self,job):return False
    rt.workers={'left':Worker()};rt.pending['left']=('pending',old,now-2000,deadline)
    try:rt._arms(now)
    finally:rt.workers={}
    assert rt.arm_intents['left']is old and rt.sources['left']is old.source
    expires=old.source.earliest_ns+200_000_000
    assert rt.body.deadline('left')==expires<latest.source.earliest_ns+200_000_000
    rt._fence(expires-1)
    assert rt.body.mode('left')=='pursuit'and rt.body.mode('right')=='pursuit'
    rt._fence(expires)
    assert rt.body.mode('left')!='pursuit'and rt.body.mode('right')=='pursuit'
    assert rt.body.deadline('left')==expires and rt.supervisor.operator_enabled
