"""Private targeted rollback cases; no physical or timing claim."""
import time
import pytest
from types import SimpleNamespace
from runtime import MinimalRuntime,configuration
from transaction_test_support import CANDIDATE,rig,initial,prepare_recovery,HAZARD,observe,check_reader
from teleop_v2.y_gesture import EnableDisableRequest


def prepare_aborted_park(rt,f):
    assert f.state('y',True).accepted
    f.health();assert f.state('y',False).accepted
    now=time.monotonic_ns();request=EnableDisableRequest(kind='disable',edge_generation=0,
        edge_original_ns=now,source_original_ns=now,recognized_ns=now,context=rt.operations.context())
    assert rt.request_operation(request,now) and rt.operations.abort('test_abort',time.monotonic_ns())
    for _ in range(6):
        started=time.monotonic();f.health();rt.step();time.sleep(max(0,.04-(time.monotonic()-started)))
    f.health();assert f.state('y',False).accepted


@pytest.mark.parametrize('supported',[False,True])
@pytest.mark.parametrize('disable_mode',['false','raise','interrupt'])
def test_monitor_rearm_rejection_revokes_before_disable(monkeypatch,supported,disable_mode):
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt)
        if supported:prepare_aborted_park(rt,f)
        old=rt.native
        rt.collision_coverage=SimpleNamespace(result=rt.collision_result,hold=False,coverage_deadline_ns=time.monotonic_ns()+1_000_000_000)
        rt.collision_monitor=SimpleNamespace(ready=True,rearm_after_enable=lambda:False,close=lambda:{})
        monkeypatch.setattr(rt,'_poll_collision',lambda *args,**kwargs:None)
        def disable(*args,**kwargs):
            if disable_mode=='raise':raise RuntimeError('injected_disable_error')
            if disable_mode=='interrupt':raise KeyboardInterrupt('injected_disable_interrupt')
            return False
        monkeypatch.setattr(rt.supervisor,'disable_operation',disable)
        if disable_mode=='interrupt':
            with pytest.raises(KeyboardInterrupt,match='injected_disable_interrupt'):f.state('y',True)
        else:
            ack=f.state('y',True);assert not ack.accepted and ack.reason=='enable_rejected'
            cached=f.dispatch._acks.get(('y:global',f.seq[('y','global')]))
            assert cached is None or not cached[1].accepted
        assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
        assert not any(c.grabbed for c in rt.supervisor.channels.values())
        assert rt.plant.support_enabled and rt.native is not None and rt.native.driver.ctx
        if supported:assert rt.native is old and old.driver.ctx
        assert not rt._global_common(time.monotonic_ns())
        if disable_mode=='raise':
            assert any('injected_disable_error' in e.get('error','') for e in rt.events)


def test_stop_generation_survives_rearm_failure_rollback(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);original_stop=rt.supervisor.stop_generation
        rt.collision_coverage=SimpleNamespace(result=rt.collision_result,hold=False,
            coverage_deadline_ns=time.monotonic_ns()+1_000_000_000)
        def stop_then_reject():
            now=time.monotonic_ns()
            rt.supervisor.button_b(True,rt.supervisor.owner,rt.supervisor.session_epoch,now)
            return False
        rt.collision_monitor=SimpleNamespace(ready=True,rearm_after_enable=stop_then_reject,close=lambda:{})
        monkeypatch.setattr(rt,'_poll_collision',lambda *args,**kwargs:None)
        monkeypatch.setattr(rt.supervisor,'disable_operation',lambda *args,**kwargs:False)
        ack=f.state('y',True)
        assert not ack.accepted and rt.supervisor.stop_latched
        assert rt.supervisor.stop_generation==original_stop+1
        assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
        assert not any(c.grabbed for c in rt.supervisor.channels.values())
        native=rt.native;signal=native.driver.signal;calls=[]
        def track(mask=63,stop=False):
            calls.append((mask,stop));return signal(mask,stop)
        monkeypatch.setattr(native.driver,'signal',track);native.flush()
        assert any(stop for _,stop in calls)
