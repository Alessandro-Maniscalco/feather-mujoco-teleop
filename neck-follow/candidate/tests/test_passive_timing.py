"""Passive observations use bounded fakes/shared slots, never a plant or owner."""
from contextlib import contextmanager
from pathlib import Path
from queue import Empty
from types import SimpleNamespace as NS
import copy,json,pickle
import pytest
import teleop_v2.workers as w
import browser_actions as b
from collision_monitor import CollisionMonitor

class Flag:
    def __init__(self):self.value=False
    def is_set(self):return self.value
    def set(self):self.value=True
class Slot:
    def __init__(self,stop=None,fail=False):self.last=None;self.overwrites=0;self.stop=stop;self.fail=fail;self.closed=0
    def put_nowait(self,value):
        if self.fail:raise RuntimeError('observation unavailable')
        self.last=value
        if self.stop:self.stop.set()
    def get_nowait(self):
        if self.fail:raise Empty
        if self.last is None:raise Empty
        value=self.last;self.last=None;return value
    def get(self,timeout=None):return self.get_nowait()
    def cancel_join_thread(self):pass
    def close(self):self.closed+=1

def run(progress=True,fail=False,expired=False):
    stop=Flag();ready=Flag();incoming=Slot();outgoing=Slot(stop);slot=Slot(fail=fail)if progress else None
    incoming.last=w._snapshot(w.Job('id',1 if expired else (1<<63)-1,dict(value=7)))
    health=NS(value=0);shutdown=tuple(NS(value=0)for _ in range(3))
    w._run(lambda:lambda p:p,(),incoming,outgoing,ready,stop,health,NS(value=b''),NS(value=0),progress=slot,shutdown_times=shutdown)
    result=w.DeferredResult.from_envelope(outgoing.last).materialize()
    return result,slot,health,shutdown

@pytest.mark.parametrize('progress,fail,expired',[(False,False,False),(True,False,False),(True,True,False),(True,False,True)])
def test_real_worker_loop_result_protocol_and_observer_failure_passivity(progress,fail,expired):
    result,slot,health,shutdown=run(progress,fail,expired)
    assert health.value==1 and all(x.value>0 for x in shutdown)
    assert result.identity=='id'and len(w.Result.__dataclass_fields__)==6
    assert result.error==('expired_before_work'if expired else None)
    assert result.payload==(None if expired else dict(value=7))
    if progress and not fail:
        witness=slot.last;assert len(pickle.dumps(witness,protocol=5))<4096
        observation=w._publication_observation(witness,result,witness['publication_finished_ns']+1)
        assert observation is not None
        assert observation['finished_ns']<=observation['publication_started_ns']<=observation['publication_finished_ns']<=observation['owner_received_ns']

def test_missing_process_cpu_observation_does_not_fail_compute(monkeypatch):
    monkeypatch.setattr(w.time,'process_time_ns',lambda:(_ for _ in()).throw(OSError('unavailable clock')))
    result,slot,health,_=run();assert result.payload==dict(value=7)and health.value==1
    assert slot.last['compute_process_cpu_ns']is None
    assert w._publication_observation(slot.last,result,slot.last['publication_finished_ns']+1)is None

@pytest.mark.parametrize('damage',['missing','identity','deadline','started','finished','error','stage','published','serial','cpu','time','overlap','shape'])
def test_unmatched_incomplete_malformed_and_next_job_observations_are_unavailable(damage):
    result,slot,_,_=run();value=copy.deepcopy(slot.last);received=value['publication_finished_ns']+1
    if damage=='missing':value.pop('publication_finished_ns')
    elif damage in ('identity','error'):value['identity'if damage=='identity'else'result_error']='other'
    elif damage in ('deadline','started','finished'):value[damage+'_ns'if damage!='deadline'else'deadline_ns']+=1
    elif damage=='stage':value['stage']='compute_started'
    elif damage=='published':value['published']=False
    elif damage=='serial':value['serial']=False
    elif damage=='cpu':value['compute_thread_cpu_ns']=-1
    elif damage=='time':value['publication_finished_ns']=received+1
    elif damage=='overlap':value['identity']='next-job'
    else:value=[]
    assert w._publication_observation(value,result,received)is None

@pytest.mark.parametrize('kind',['valid','torn','unfinished','mismatch','disabled'])
def test_actual_owner_poll_never_waits_or_changes_the_result(kind):
    result,slot,_,_=run();worker=object.__new__(w.LatestWorker);worker.outgoing=Slot();worker.outgoing.last=(result.identity,result.deadline_ns,result.started_ns,result.finished_ns,result.error,w._snapshot(result));worker.progress=slot;worker.result_timing=True
    if kind=='torn':slot.fail=True
    elif kind=='unfinished':slot.last['stage']='publication_started'
    elif kind=='mismatch':slot.last['identity']='next'
    elif kind=='disabled':worker.progress=None
    received=worker.poll();assert received==result
    assert (worker.last_result_timing is not None)is(kind=='valid')
    assert worker.poll()is None and worker.last_result_timing is None

class Clock:
    def __init__(self,fail=False):self.wall=100;self.thread=200;self.process=300;self.fail=fail
    def monotonic_ns(self):self.wall+=10;return self.wall
    def thread_time_ns(self):self.thread+=3;return self.thread
    def process_time_ns(self):
        if self.fail:raise OSError('no process clock')
        self.process+=5;return self.process

def ingress(monkeypatch,poses=2,fail=False,legacy=False):
    clock=Clock(fail);monkeypatch.setattr(b,'time',clock);trace=[]
    @contextmanager
    def batch(now):
        trace.append('enter');yield;trace.append('finalize')
    obj=object.__new__(b.BrowserActions);obj.closed=False;obj.runtime=NS(supervisor=object());obj.route=NS(transport=object(),take_control_events=lambda:[])
    obj.poll_clock=lambda:trace.append('clock')or True
    obj.dispatcher=NS(handoff_witness_policy=None if legacy else'overlapping_original_true_edges_v1',ingress_batch=batch,ingress_policy='complete_owned_ingress_before_expiry_v1')
    obj.rows=[];obj.counts=dict(empty_ingress_polls=0);obj._pump_intents=lambda packets,valid:trace.append(('poses',len(packets),valid))
    return obj,trace,clock

@pytest.mark.parametrize('poses',[0,1,2])
def test_actual_ingress_phase_partition_and_original_two_pose_bound(monkeypatch,poses):
    obj,trace,_=ingress(monkeypatch,poses);obj.pump([{}for _ in range(poses)])
    if not poses:
        assert trace==['clock']and not obj.rows;return
    assert trace==['clock','enter',('poses',poses,True),'finalize']
    row=obj.rows[-1];timing=row['passive_timing'];assert row['actions']==0 and timing['pose_count']==poses
    assert timing['batch']['wall_ns']==sum(timing[k]['wall_ns']for k in('enter','actions','poses','finalize'))
    assert all(timing[k]['process_cpu_ns']>=timing[k]['thread_cpu_ns']>=0 for k in('batch','enter','actions','poses','finalize'))
    assert len(json.dumps(row))<8192

def test_oversized_pose_batch_keeps_same_control_error(monkeypatch):
    obj,trace,_=ingress(monkeypatch)
    with pytest.raises(ValueError,match='bounded_owned_pose_handoff2'):obj.pump([{}, {}, {}])
    assert ('poses',3,True)not in trace and not obj.rows

def test_unavailable_ingress_clock_and_legacy_order_preserve_control(monkeypatch):
    obj,trace,_=ingress(monkeypatch,fail=True);obj.pump([{},{}]);assert obj.rows[-1]['passive_timing']['batch']is None
    assert trace==['clock','enter',('poses',2,True),'finalize']
    obj,trace,_=ingress(monkeypatch,legacy=True);obj.pump([{},{}]);assert trace==['clock','enter','finalize',('poses',2,True)]
    assert obj.rows[-1]['passive_timing']['poses_in_batch']is False

@pytest.mark.parametrize('bad',[False,True])
def test_collision_monitor_records_matching_timing_without_changing80ms_or_clear(bad):
    result,slot,_,_=run();observation=w._publication_observation(slot.last,result,slot.last['publication_finished_ns']+1)
    if bad:observation['identity']='next'
    worker=NS(last_result_timing=observation);m=CollisionMonitor(NS(identity='config'),'model',7,worker=worker)
    stamp=result.started_ns-10;identity=result.identity;sample=dict(sample_ns=stamp,revision=1,simulation_s=1.,qpos_sha256='hash')
    m.pending[identity]=(stamp+80_000_000,sample)
    value=w.Result(identity,result.deadline_ns,result.started_ns,result.finished_ns,dict(snapshot=sample,model_identity='model',configuration_identity='config',result=dict(accepted=True,reason='clear',snapshot='measured',pair=None,margin_m=.01,elapsed_ns=1,queries=1)),None)
    assert m._accept(value,slot.last['publication_finished_ns']+10)
    assert m.last['deadline_ns']==stamp+80_000_000 and m.hold_reason is None
    assert (m.last_attempt['passive_timing']is None)is bad

@pytest.mark.parametrize('enabled',[False,True])
def test_constructor_failure_closes_all_optional_slots_without_starting_worker(monkeypatch,enabled):
    from teleop_v2 import lifetime
    monkeypatch.setattr(lifetime,'ensure_owned_scope',lambda:None)
    slots=[]
    def slot(capacity):s=Slot();s.capacity=capacity;slots.append(s);return s
    process=NS(pid=None,start=lambda:(_ for _ in()).throw(RuntimeError('expected_start_failure')))
    context=NS(RawArray=lambda *a:NS(value=b''),Process=lambda **kw:process)
    monkeypatch.setattr(w.mp,'get_context',lambda *a:context);monkeypatch.setattr(w,'LatestSharedSlot',slot);monkeypatch.setattr(w,'SharedFlag',Flag);monkeypatch.setattr(w,'AtomicValue',lambda v:NS(value=v))
    with pytest.raises(RuntimeError,match='expected_start_failure'):w.LatestWorker(lambda:None,progress_witness=enabled)
    assert len(slots)==(3 if enabled else 2)and all(s.closed==1 for s in slots)
    if enabled:assert slots[-1].capacity==4096

def test_close_releases_progress_once_and_remains_idempotent():
    worker=object.__new__(w.LatestWorker);worker._cleanup=None;worker.stop=Flag();worker.process=NS(join=lambda t:None,is_alive=lambda:False,exitcode=0)
    worker.incoming=Slot();worker.outgoing=Slot();worker.progress=Slot();worker.dropped=0;worker.output_drops=NS(value=0);worker.health=NS(value=1);worker.archive=None;worker.initialization_error=NS(value=b'');worker.shutdown_times=tuple(NS(value=0)for _ in range(3));worker.leader=NS(close=lambda:None)
    receipt=worker.close();assert worker.close()is receipt
    assert all(s.closed==1 for s in(worker.incoming,worker.outgoing,worker.progress))


def test_existing_progress_consumer_is_not_drained_without_explicit_result_timing():
    result,slot,_,_=run();worker=object.__new__(w.LatestWorker);worker.progress=slot;worker.result_timing=False;worker.outgoing=Slot();worker.outgoing.last=(result.identity,result.deadline_ns,result.started_ns,result.finished_ns,result.error,w._snapshot(result))
    assert worker.poll()==result and worker.last_result_timing is None and slot.last is not None


def test_missing_explicit_error_binding_is_unavailable():
    result,slot,_,_=run();slot.last.pop('result_error')
    assert w._publication_observation(slot.last,result,slot.last['publication_finished_ns']+1)is None

@pytest.mark.parametrize('value',[True,1,'true'])
def test_result_observation_requires_explicit_progress_selection(monkeypatch,value):
    from teleop_v2 import lifetime
    monkeypatch.setattr(lifetime,'ensure_owned_scope',lambda:None)
    with pytest.raises(ValueError,match='result_timing_requires_progress_witness'):
        w.LatestWorker(lambda:None,result_timing=value)
