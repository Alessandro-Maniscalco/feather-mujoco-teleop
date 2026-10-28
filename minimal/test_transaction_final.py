"""Inverted independent reviewer probes for fail-closed final validation."""
import time
import pytest
from runtime import MinimalRuntime,configuration
from transaction_test_support import CANDIDATE,rig,initial,prepare_recovery,HAZARD,observe,check_reader
from teleop_v2.y_gesture import EnableDisableRequest


def inject_validator_failure(f,rt):
    original=rt._final_transaction
    def broken(kind,source,frame,commit=True):
        expected,valid,rollback=rt._pending_transaction
        def raises(*args):raise RuntimeError('injected_final_validator')
        rt._pending_transaction=(expected,raises,rollback)
        return original(kind,source,frame,commit)
    f.dispatch.final_transaction_handler=broken


def test_enable_final_validator_exception_revokes_and_clears_cache():
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);inject_validator_failure(f,rt)
        with pytest.raises(RuntimeError,match='injected_final_validator'):f.state('y',True)
        assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
        assert not any(c.grabbed for c in rt.supervisor.channels.values())
        assert rt._pending_transaction is None and rt.plant.support_enabled and rt.native.driver.ctx
        assert not any(v[1].reason=='enable_acknowledged' for v in f.dispatch._acks.values())


def test_recovery_final_validator_exception_revokes_and_clears_cache(rig,monkeypatch):
    rt,f=rig;old,witness=prepare_recovery(rt,f,monkeypatch);prior=dict(rt.supervisor._actions)
    inject_validator_failure(f,rt)
    with pytest.raises(RuntimeError,match='injected_final_validator'):
        f.action('begin_grab','left',presented_frame=f.shown(),selection=witness)
    assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
    assert not rt.supervisor.channels['left'].grabbed and dict(rt.supervisor._actions)==prior
    assert rt._pending_transaction is None and rt.plant.support_enabled and rt.native.driver.ctx
    assert not any(v[1].reason=='recovery_grab_acknowledged' for v in f.dispatch._acks.values())


def test_rearm_interrupt_preserves_supported_hold(monkeypatch):
    from teleop_v2.y_gesture import EnableDisableRequest
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);assert f.state('y',True).accepted
        f.health();assert f.state('y',False).accepted
        now=time.monotonic_ns();req=EnableDisableRequest(kind='disable',edge_generation=0,
            edge_original_ns=now,source_original_ns=now,recognized_ns=now,context=rt.operations.context())
        assert rt.request_operation(req,now) and rt.operations.abort('test_abort',time.monotonic_ns())
        for _ in range(6):
            tick=time.monotonic();f.health();rt.step();time.sleep(max(0,.04-(time.monotonic()-tick)))
        f.health();assert f.state('y',False).accepted
        native=rt.native;ctx=native.driver.ctx
        def fail():raise KeyboardInterrupt('injected_rearm')
        monkeypatch.setattr(native,'rearm_at_rest',fail)
        with pytest.raises(KeyboardInterrupt,match='injected_rearm'):f.state('y',True)
        assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
        assert rt.plant.support_enabled and rt.native is native and native.driver.ctx==ctx
        cached=f.dispatch._acks.get(('y:global',f.seq[('y','global')]))
        assert cached is None or not cached[1].accepted


def test_enable_dispatcher_handoff_exception_revokes_provisional_authority(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt)
        def fail(*args,**kwargs):raise RuntimeError('injected_enable_handoff')
        monkeypatch.setattr(f.dispatch,'_capture_enable_health',fail)
        with pytest.raises(RuntimeError,match='injected_enable_handoff'):f.state('y',True)
        assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
        assert rt._pending_transaction is None
        assert not any(v[1].reason=='enable_acknowledged' for v in f.dispatch._acks.values())


def test_recovery_dispatcher_refresh_exception_revokes_provisional_grab(rig,monkeypatch):
    rt,f=rig;old,witness=prepare_recovery(rt,f,monkeypatch);prior=dict(rt.supervisor._actions)
    refresh=f.dispatch._refresh_enable_health
    def fail_after_grab(now):
        if rt.supervisor.channels['left'].grabbed:raise RuntimeError('injected_recovery_refresh')
        return refresh(now)
    monkeypatch.setattr(f.dispatch,'_refresh_enable_health',fail_after_grab)
    with pytest.raises(RuntimeError,match='injected_recovery_refresh'):
        f.action('begin_grab','left',presented_frame=f.shown(),selection=witness)
    assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
    assert not rt.supervisor.channels['left'].grabbed and dict(rt.supervisor._actions)==prior
    assert rt._pending_transaction is None
    assert not any(v[1].reason=='recovery_grab_acknowledged' for v in f.dispatch._acks.values())
