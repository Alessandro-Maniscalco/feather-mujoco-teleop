"""Pure clock-order regression; no owner, worker process or model construction."""
from pathlib import Path
from types import SimpleNamespace as NS
from dataclasses import asdict,replace
import ast,json
import numpy as np
import pytest
import collision_monitor as cm
from collision import CollisionResult
from teleop_v2.workers import Result

class Worker:
    def __init__(self):
        self.values=[];self.jobs=[];self.health=NS(value=1)
        self.process=NS(is_alive=lambda:True);self.dropped=0;self.output_drops=NS(value=0)
    def submit(self,j):self.jobs.append(j);return True
    def poll(self):return self.values.pop(0)if self.values else None

class Clock:
    def __init__(self,*times):self.times=list(times);self.last=times[-1]
    def monotonic_ns(self):
        if self.times:self.last=self.times.pop(0)
        return self.last

def monitor(limit=120_000_000,prime=True):
    w=Worker();m=cm.CollisionMonitor(NS(identity='c'),'m',7,worker=w,max_age_ns=limit)
    q=np.array([0.,0.,0.,1.,0.,0.,0.])
    assert m.submit(q,sample_ns=1_000_000_000,revision=1,simulation_s=0.,now_ns=1_000_000_000)
    j=w.jobs[-1]
    p=dict(snapshot=j.payload['snapshot'],model_identity='m',configuration_identity='c',
           result=asdict(CollisionResult(True,'clear','measured',margin_m=.1,elapsed_ns=9,queries=1)))
    w.values.append(Result(j.identity,j.deadline_ns,1_000_000_001,1_000_000_010,p,None))
    if prime:assert not m.poll(1_001_000_000).hold
    return m,w

def runtime_poll(clock):
    source=Path(cm.__file__).with_name('runtime.py').read_text()
    cls=next(n for n in ast.parse(source).body if isinstance(n,ast.ClassDef)and n.name=='MinimalRuntime')
    fn=next(n for n in cls.body if isinstance(n,ast.FunctionDef)and n.name=='_poll_collision')
    ns={'time':clock,'CollisionResult':CollisionResult}
    exec(compile(ast.Module(body=[fn],type_ignores=[]),'<exact_runtime_method>','exec'),ns)
    return ns['_poll_collision']

def test_runtime_relative_horizon_survives_delayed_monitor_entry(monkeypatch):
    m,w=monitor();clock=Clock(1_010_000_000,1_014_000_000,1_014_000_100)
    monkeypatch.setattr(cm,'time',clock);holds=[]
    rt=NS(collision_monitor=m,last_observation=NS(revision=1),collision_submitted_revision=1,
          supervisor=NS(operator_enabled=True),collision_recovery=False,
          _collision_hold=lambda *x:holds.append(x))
    runtime_poll(clock)(rt)
    assert not rt.collision_coverage.hold and not holds
    assert rt.collision_coverage.coverage_deadline_ns==1_120_000_000

@pytest.mark.parametrize('limit',[80_000_000,120_000_000])
@pytest.mark.parametrize('offset,held',[(-1,False),(0,True),(1,True)])
def test_receipt_plus_existing2ms_is_strict_original_horizon(monkeypatch,limit,offset,held):
    m,w=monitor(limit);deadline=1_000_000_000+limit
    monkeypatch.setattr(cm,'time',Clock(deadline-10_000_000,deadline-2_000_000+offset))
    c=m.poll(lookahead_ns=2_000_000)
    assert c.hold is held and c.sample_ns==1_000_000_000
    assert c.coverage_deadline_ns==deadline
    if held:assert c.reason=='collision_coverage_stale'

def test_actual_receipt_validates_result_finished_after_poll_entry(monkeypatch):
    m,w=monitor(prime=False);w.values[:]=[replace(w.values[0],finished_ns=1_014_000_000)]
    monkeypatch.setattr(cm,'time',Clock(1_010_000_000,1_015_000_000))
    c=m.poll(lookahead_ns=2_000_000)
    assert not c.hold and c.received_ns==1_015_000_000
    assert c.checked_ns==1_014_000_000 and c.coverage_deadline_ns==1_120_000_000

@pytest.mark.parametrize('value',[True,False,-1,2_000_001,2_000_000.0,'2000000'])
def test_invalid_lookahead_is_rejected_without_worker_read(monkeypatch,value):
    m,w=monitor(prime=False)
    monkeypatch.setattr(cm,'time',Clock(1_010_000_000))
    assert m.poll(lookahead_ns=value).reason=='collision_horizon_invalid'
    assert len(w.values)==1 and m.accepted==0

@pytest.mark.parametrize('kwargs',[dict(now_ns=1_010_000_000),dict(horizon_ns=1_012_000_000)])
def test_ambiguous_explicit_clock_or_absolute_horizon_is_rejected(monkeypatch,kwargs):
    m,w=monitor(prime=False);monkeypatch.setattr(cm,'time',Clock(1_010_000_000))
    assert m.poll(lookahead_ns=2_000_000,**kwargs).reason=='collision_horizon_invalid'
    assert len(w.values)==1

def test_absolute_horizon_and_explicit_clock_contract_remain_strict(monkeypatch):
    m,w=monitor();monkeypatch.setattr(cm,'time',Clock(1_013_000_000))
    assert m.poll(horizon_ns=1_012_000_000).reason=='collision_horizon_invalid'
    m,w=monitor();assert m.poll(1_010_000_000,horizon_ns=1_009_999_999).reason=='collision_horizon_invalid'

def test_delayed_receipt_crossing_original_expiry_latches_without_rebase(monkeypatch):
    m,w=monitor(prime=False);monkeypatch.setattr(cm,'time',Clock(1_010_000_000,1_120_000_000))
    c=m.poll(lookahead_ns=2_000_000)
    assert c.reason=='collision_coverage_stale'and c.coverage_deadline_ns==1_120_000_000
    assert m.poll(1_121_000_000).hold

@pytest.mark.parametrize('stage',['entry','receipt'])
def test_relative_horizon_overflow_is_invalid(monkeypatch,stage):
    m,w=monitor()
    times=[(1<<63)-1]if stage=='entry'else[1_010_000_000,(1<<63)-1]
    monkeypatch.setattr(cm,'time',Clock(*times))
    assert m.poll(lookahead_ns=2_000_000).reason=='collision_horizon_invalid'

def test_prior_sticky_failure_is_never_rearmed_by_relative_poll(monkeypatch):
    m,w=monitor();m._hold('collision_threshold')
    monkeypatch.setattr(cm,'time',Clock(1_010_000_000,1_010_000_100))
    assert m.poll(lookahead_ns=2_000_000).reason=='collision_threshold'

def test_zero_lookahead_retains_current_real_clock_default(monkeypatch):
    m,w=monitor();monkeypatch.setattr(cm,'time',Clock(1_010_000_000,1_011_000_000))
    assert not m.poll(lookahead_ns=0).hold

def test_v18_original_first_cause_with_fresh120ms_coverage(monkeypatch):
    path=Path(__file__).with_name('g4_capture120_v18_fixture.json')
    try:raw=path.read_text()
    except FileNotFoundError:pytest.skip('private historical collision-clock fixture not supplied')
    f=json.loads(raw)
    a=f['owner_gate']['monitor']['latest_attempt'];hold=f['owner_hold']['row']['event']['now_ns']
    w=Worker();m=cm.CollisionMonitor(NS(identity='c'),'m',7,worker=w)
    m.epoch=a['identity'].split(':')[0];m.pending[a['identity']]=(a['deadline_ns'],a['snapshot'])
    payload=dict(snapshot=a['snapshot'],model_identity='m',configuration_identity='c',result=a['result'],first_failure=None)
    w.values.append(Result(a['identity'],a['scheduler_deadline_ns'],a['started_ns'],a['finished_ns'],payload,None))
    assert not m.poll(a['received_ns']).hold
    monkeypatch.setattr(cm,'time',Clock(hold,hold))
    c=m.poll(lookahead_ns=2_000_000)
    assert not c.hold and c.coverage_deadline_ns==a['snapshot']['sample_ns']+120_000_000
    assert hold-a['snapshot']['sample_ns']==45_070_008
    assert f['owner_hold']['row']['event']['reason']=='collision_horizon_invalid'
