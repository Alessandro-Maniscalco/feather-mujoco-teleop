"""Private integrated lifecycle tests; no timing qualification."""
import time
import pytest
import runtime
from runtime import MinimalRuntime,configuration
from transaction_test_support import CANDIDATE,initial,rig,prepare_recovery


def test_startup_context_retained_and_enable_never_constructs(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        native=rt.native;ctx=native.driver.ctx;assert ctx and not rt.plant.support_enabled
        f=initial(rt)
        monkeypatch.setattr(runtime,'NativeExecution',lambda *a,**k:pytest.fail('construction after ingress'))
        import native_driver.sdk as sdk
        monkeypatch.setattr(sdk,'prepare',lambda:pytest.fail('file verification after ingress'))
        f.health();assert f.state('y',True).accepted
        assert rt.native is native and native.driver.ctx==ctx and rt.supervisor.operator_enabled
        f.state('b',True);rt.native.flush()
        assert rt.supervisor.stop_latched and not native.rearm_at_rest()
        assert native.driver.ctx==ctx


def test_repeat_stop_reset_held_y_reuses_one_context(rig,monkeypatch):
    rt,f=rig;native=rt.native;ctx=native.driver.ctx
    monkeypatch.setattr(runtime,'NativeExecution',lambda *a,**k:pytest.fail('construction after ingress'))
    for iteration in range(2):
        old,witness=prepare_recovery(rt,f,monkeypatch)
        assert old is native and not rt.supervisor.stop_latched and not rt.supervisor.operator_enabled
        ack=f.action('begin_grab','left',presented_frame=f.shown(),selection=witness)
        assert ack.accepted and rt.collision_recovery and rt.native is native
        assert native.driver.ctx==ctx and native.stop_generation==rt.supervisor.stop_generation
        assert rt.supervisor.channels['left'].grabbed and rt.plant.support_enabled
        f.health();f.state('y',False);f.state('release',False,'left')
        assert not rt.collision_recovery and not rt.supervisor.operator_enabled


def test_native_rearm_rejects_numerical_fault(rig):
    rt,f=rig;d=rt.native.driver
    rt.plant.data.qvel[rt.plant.body_dofs[0]]=2.
    row=d.run(steps=1);assert row['fault']&~128
    assert not d.rearm_at_rest(True) and d.lib.driver_fault(d.ctx)&~128


def test_rearm_refusal_does_not_grant_enable_or_drop_context(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);native=rt.native;ctx=native.driver.ctx
        monkeypatch.setattr(native.driver,'rearm_at_rest',lambda *_:False)
        ack=f.state('y',True)
        assert not ack.accepted and not rt.supervisor.operator_enabled and not rt.plant.support_enabled
        assert rt.native is native and native.driver.ctx==ctx
        assert any(e.get('kind')=='native_setup_failed' for e in rt.events)


@pytest.mark.parametrize('failure',['event','ack'])
def test_reset_failure_cannot_clear_native_stop_without_positive_ack(rig,monkeypatch,failure):
    rt,f=rig;native=rt.native
    if failure=='event':
        original=rt.supervisor._event
        def event(now,kind,channel,reason,*args,**kwargs):
            if kind=='reset_ack':raise RuntimeError('injected_reset_failure')
            return original(now,kind,channel,reason,*args,**kwargs)
        monkeypatch.setattr(rt.supervisor,'_event',event)
    else:
        original=f.dispatch._remember
        def remember(key,fingerprint,ack):
            if ack.reason=='reset_acknowledged':raise RuntimeError('injected_reset_failure')
            return original(key,fingerprint,ack)
        monkeypatch.setattr(f.dispatch,'_remember',remember)
    with pytest.raises(RuntimeError,match='injected_reset_failure'):
        prepare_recovery(rt,f,monkeypatch)
    assert not rt.supervisor.stop_latched  # Existing supervisor failure boundary.
    assert rt.supervisor._acknowledged_reset is None and rt.at_rest(time.monotonic_ns())
    assert not native.rearm_at_rest() and native.stop_generation!=rt.supervisor.stop_generation


def test_partial_worker_startup_closes_native_and_started_worker(monkeypatch):
    created=[];closed=[];original=runtime.NativeExecution
    def capture(*args,**kwargs):
        item=original(*args,**kwargs);created.append(item);return item
    class Worker:
        def close(self):closed.append(True);return {'complete':True}
    def worker(_factory,_cfg,side,**kwargs):
        if side=='right':raise RuntimeError('injected_worker_startup')
        return Worker()
    monkeypatch.setattr(runtime,'NativeExecution',capture)
    monkeypatch.setattr(runtime,'LatestWorker',worker)
    with pytest.raises(RuntimeError,match='injected_worker_startup'):
        MinimalRuntime(configuration(CANDIDATE),workers=True)
    assert len(created)==1 and created[0].driver.ctx is None and closed==[True]
