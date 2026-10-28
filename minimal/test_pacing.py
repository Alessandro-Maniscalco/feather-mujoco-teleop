"""Pacer integration, bounded evidence and final-ingress regressions."""
import gc,json,sys
from pathlib import Path
from types import SimpleNamespace
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parent))
from test_runtime import rig,CANDIDATE
from pacing import CyclePacer,BoundedRecords,GCAudit


def test_selected_cycle_pacer_covers_stimulus_and_carries_recording_tail(monkeypatch):
    import pacing
    raw=json.loads((CANDIDATE/'profiles/normal-teleop-owner40-work50-ceiling65-head-coverage-v1-prospective.json').read_text())
    clock=iter([0,10,48_000_000,46_000_010,50_000_000,48_000_010,60_000_000,57_000_010])
    # Pair monotonic/thread observations to cover control plus post-row recording.
    monkeypatch.setattr(pacing.time,'monotonic_ns',lambda:next(clock))
    monkeypatch.setattr(pacing.time,'thread_time_ns',lambda:next(clock))
    p=CyclePacer(SimpleNamespace(raw=raw));token=p.begin();a=p.finish(token)
    assert a['loop_work_ns']==48_000_000 and a['loop_thread_cpu_ns']==46_000_000
    token=p.begin();b=p.finish(token)
    assert b['carried_tail_cpu_ns']==2_000_000 and b['loop_thread_cpu_ns']==11_000_000
    assert b['loop_start_gap_ns']==50_000_000
    assert a['pacing']['cpu_burst_ns']==5_000_000
    assert b['pacing']['next_start_ns']>=90_000_000


def test_records_keep_original_snapshot_and_report_capacity_loss():
    rows=BoundedRecords(max_records=2,max_bytes=1024)
    original={'source':{'original_ns':7},'values':[1,2]}
    assert rows.append(original);original['source']['original_ns']=99
    assert rows.append({'source':None}) and not rows.append({'third':True})
    assert list(rows)==[{'source':{'original_ns':7},'values':[1,2]},{'source':None}]
    assert rows.receipt()['dropped']==1 and not rows.receipt()['complete']
    assert all(type(raw)is bytes and not gc.is_tracked(raw) for raw in rows.rows)


def test_gc_brackets_preserve_collection_and_restore_callbacks():
    prior=tuple(gc.callbacks);audit=GCAudit();gc.collect();receipt=audit.close()
    assert tuple(gc.callbacks)==prior and receipt['complete']
    assert any(row['generation']==2 and row['completed_ns']>=row['started_ns'] and row['thread_cpu_ns']>=0 for row in receipt['events'])


def test_stop_received_during_collision_is_ingressed_before_actuation(rig):
    rt,f=rig
    assert f.action('head',presented_frame=f.shown(),head_orientation=(0.,0.,0.,1.)).accepted
    check=rt.collision.check;pending=[];dispatched=[];samples=[]
    def delayed_check(*args):
        result=check(*args);pending.append(True);return result
    def ingress(_):
        if pending and not dispatched:
            dispatched.append(True);assert f.state('b',True).accepted
    rt.collision.check=delayed_check
    record=rt.step(health_ingress=ingress,sink=lambda o,g,r,w:samples.append(r.velocity.copy()))
    assert dispatched and rt.supervisor.stop_latched
    assert all(max(abs(v))==0 for v in samples)
    # Stop dispatch and native interval fences do not require per-step Python callbacks.
    assert record['ingress_work_ns']>0
    assert record['final_revision']-record['first_revision']==20
    assert record['final_sample_ns']==rt.last_observation.sample_ns
    assert record['final_simulation_s']==rt.last_observation.simulation_time_s
    assert record['owner_completed_ns']>=record['final_sample_ns']>=record['owner_started_ns']
    assert not rt.faults


def test_preinterval_binding_matches_exact_applied_references(rig):
    rt,f=rig;samples=[]
    assert f.action('head',presented_frame=f.shown(),head_orientation=(0.,0.,0.,1.)).accepted
    def sink(o,g,reference,wheels):
        binding=rt.last_applied_interval
        assert binding['body_reference'] is reference and binding['wheel_reference'] is wheels
        assert binding['prior_revision']+1==o.original.revision
        assert binding['prior_sample_ns']<=binding['fence_ns']<=o.original.sample_ns
        assert binding['support_enabled'] and not binding['parking']
        samples.append(binding)
    record=rt.step(sink=sink)
    assert len(samples)==20
    assert samples[0]['prior_revision']==record['first_revision']
    assert samples[-1]['prior_revision']+1==record['final_revision']
    assert all(len(binding['axes'])==6 for binding in samples)
    assert all(next(axis for axis in binding['axes'] if axis[0]=='head')[4] is rt.sources['head'] for binding in samples)


def test_publication_tail_is_charged_before_pacing_sleep(monkeypatch):
    import pacing
    raw=json.loads((CANDIDATE/'profiles/normal-teleop-owner40-work50-ceiling65-head-coverage-v1-prospective.json').read_text())
    wall=iter([0,50_000_000,52_000_000,52_000_000]);cpu=iter([0,50_000_000,52_000_000]);slept=[]
    monkeypatch.setattr(pacing.time,'monotonic_ns',lambda:next(wall))
    monkeypatch.setattr(pacing.time,'thread_time_ns',lambda:next(cpu))
    monkeypatch.setattr(pacing.time,'sleep',slept.append)
    p=CyclePacer(SimpleNamespace(raw=raw));row=p.finish(p.begin());p.wait(row)
    assert row['publication_tail']['publication_tail_cpu_ns']==2_000_000
    assert row['publication_tail']['cpu_credit_units']==-200_000_000_000
    assert slept==[222223/1e9]
