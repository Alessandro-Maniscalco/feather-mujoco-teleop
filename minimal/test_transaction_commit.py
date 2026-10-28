"""Private candidate boundaries: synthetic faults, no timing qualification."""
import time
import pytest
from runtime import MinimalRuntime,configuration
from transaction_test_support import CANDIDATE,rig,initial,prepare_recovery,HAZARD,observe,check_reader
from teleop_v2.actions import DirectSelectionWitness


def test_native_refusal_has_no_provisional_grab_or_cache(rig,monkeypatch):
    rt,f=rig;monkeypatch.setattr(rt,'_collision_check',lambda reference=None:HAZARD)
    rt._collision_hold(HAZARD,time.monotonic_ns());old=rt.native;ctx=old.driver.ctx
    f.health();assert f.state('y',True).accepted;assert f.state('grip',True,'left').accepted
    edge=f.states[('grip','left')];point=rt.last_observation.wrists['left'][0];prior=dict(rt.supervisor._actions)
    monkeypatch.setattr(old.driver,'recover_collision',lambda _:False)
    monkeypatch.setattr(rt.supervisor,'disable_operation',lambda *args,**kwargs:False)
    ack=f.action('begin_grab','left',presented_frame=f.shown(),selection=DirectSelectionWitness(edge[1],edge[2],tuple(point)))
    assert not ack.accepted and ack.reason=='grab_rejected'
    assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
    assert not rt.supervisor.channels['left'].grabbed and dict(rt.supervisor._actions)==prior
    assert rt.native is old and old.driver.ctx==ctx and rt.plant.support_enabled
    assert rt.collision_hold is not None and not rt._global_common(time.monotonic_ns())


def test_genuine_reset_held_y_success(rig,monkeypatch):
    rt,f=rig;old,witness=prepare_recovery(rt,f,monkeypatch);old_ctx=old.driver.ctx
    ack=f.action('begin_grab','left',presented_frame=f.shown(),selection=witness)
    assert ack.accepted and ack.reason=='recovery_grab_acknowledged'
    assert rt.native is old and old.driver.ctx and rt.native.stop_generation==rt.supervisor.stop_generation
    assert rt.plant.support_enabled and rt.supervisor.operator_enabled and rt.supervisor.channels['left'].grabbed
    assert rt.collision_recovery


def test_delayed_support_commit_cannot_ack_stale_y(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);enable=rt.plant.enable_support
        def delayed():
            ok=enable();time.sleep(.25);return ok
        monkeypatch.setattr(rt.plant,'enable_support',delayed)
        ack=f.state('y',True);source=f.dispatch.y_gesture.last['source']
        assert source.upper_age(time.monotonic_ns())>=200_000_000
        assert not ack.accepted and not rt.supervisor.operator_enabled


def test_enable_brake_event_failure_has_no_provisional_authority(monkeypatch):
    import runtime
    rt=MinimalRuntime(configuration(CANDIDATE),workers=False);created=[];real=runtime.NativeExecution
    try:
        f=initial(rt);event=rt.supervisor._event
        def fail_event(now,kind,channel,reason,*args,**kwargs):
            if kind=='brake' and reason=='enable_requires_fresh_acquisition':raise RuntimeError('injected_enable_brake_event')
            return event(now,kind,channel,reason,*args,**kwargs)
        def capture(*args,**kwargs):
            item=real(*args,**kwargs);created.append(item);return item
        monkeypatch.setattr(runtime,'NativeExecution',capture);monkeypatch.setattr(rt.supervisor,'_event',fail_event)
        ack=f.state('y',True)
        assert not ack.accepted and not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
        assert not any(c.grabbed for c in rt.supervisor.channels.values())
        assert not rt.plant.support_enabled or rt.native is not None and rt.native.driver.ctx
    finally:
        rt.close()
        for item in created:
            if item.driver.ctx:item.close()


def test_enable_delayed_supervisor_event_cannot_ack_stale_y(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);event=rt.supervisor._event
        def delayed(now,kind,channel,reason,*args,**kwargs):
            if kind=='enable':time.sleep(.25)
            return event(now,kind,channel,reason,*args,**kwargs)
        monkeypatch.setattr(rt.supervisor,'_event',delayed)
        ack=f.state('y',True);source=f.dispatch.y_gesture.last['source']
        assert source.upper_age(time.monotonic_ns())>=200_000_000
        assert not ack.accepted and not rt.supervisor.operator_enabled


def test_delayed_reference_setup_cannot_ack_stale_y(monkeypatch):
    import runtime
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);constructor=runtime.TargetBodyReferences
        def delayed(*args,**kwargs):time.sleep(.25);return constructor(*args,**kwargs)
        monkeypatch.setattr(runtime,'TargetBodyReferences',delayed)
        ack=f.state('y',True);source=f.dispatch.y_gesture.last['source']
        assert source.upper_age(time.monotonic_ns())>=200_000_000
        assert not ack.accepted and not rt.supervisor.operator_enabled


def test_delayed_dispatcher_health_handoff_cannot_ack_stale_y(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);capture=f.dispatch._capture_enable_health
        def delayed(*args,**kwargs):time.sleep(.25);return capture(*args,**kwargs)
        monkeypatch.setattr(f.dispatch,'_capture_enable_health',delayed)
        ack=f.state('y',True);source=f.dispatch.y_gesture.last['source']
        assert source.upper_age(time.monotonic_ns())>=200_000_000
        assert not ack.accepted and not rt.supervisor.operator_enabled


def test_delayed_ack_cache_cannot_ack_stale_enable(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);remember=f.dispatch._remember
        def delayed(key,fingerprint,ack):
            result=remember(key,fingerprint,ack)
            if ack.reason=='enable_acknowledged':time.sleep(.25)
            return result
        monkeypatch.setattr(f.dispatch,'_remember',delayed)
        ack=f.state('y',True);source=f.dispatch.y_gesture.last['source']
        assert source.upper_age(time.monotonic_ns())>=200_000_000
        assert not ack.accepted and not rt.supervisor.operator_enabled
        assert not any(value[1].reason=='enable_acknowledged' for value in f.dispatch._acks.values())


def test_delayed_ack_cache_cannot_ack_stale_held_y(rig,monkeypatch):
    rt,f=rig;old,witness=prepare_recovery(rt,f,monkeypatch);remember=f.dispatch._remember
    def delayed(key,fingerprint,ack):
        result=remember(key,fingerprint,ack)
        if ack.reason=='recovery_grab_acknowledged':time.sleep(.25)
        return result
    monkeypatch.setattr(f.dispatch,'_remember',delayed)
    ack=f.action('begin_grab','left',presented_frame=f.shown(),selection=witness)
    assert not ack.accepted and not rt.supervisor.operator_enabled
    assert not rt.supervisor.calibrated and not rt.supervisor.channels['left'].grabbed
    assert not any(value[1].reason=='recovery_grab_acknowledged' for value in f.dispatch._acks.values())


def test_reenable_does_not_close_retained_context(monkeypatch):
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
        old=rt.native;context=old.driver.ctx
        with monkeypatch.context() as patch:
            patch.setattr(old,'close',lambda:pytest.fail('close during reenable'))
            assert f.state('y',True).accepted
        assert rt.native is old and old.driver.ctx==context and rt.plant.support_enabled


def test_held_y_grab_event_failure_rolls_back_cache_and_grab(rig,monkeypatch):
    rt,f=rig;old,witness=prepare_recovery(rt,f,monkeypatch);event=rt.supervisor._event
    prior=dict(rt.supervisor._actions)
    def fail_event(now,kind,channel,reason,*args,**kwargs):
        if kind=='begin_grab':raise RuntimeError('injected_grab_event_failure')
        return event(now,kind,channel,reason,*args,**kwargs)
    monkeypatch.setattr(rt.supervisor,'_event',fail_event)
    monkeypatch.setattr(rt.supervisor,'disable_operation',lambda *args,**kwargs:False)
    ack=f.action('begin_grab','left',presented_frame=f.shown(),selection=witness)
    assert not ack.accepted and not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
    assert not rt.supervisor.channels['left'].grabbed and dict(rt.supervisor._actions)==prior
    assert rt.plant.support_enabled and rt.native.driver.ctx
    assert any('injected_grab_event_failure' in e.get('error','') for e in rt.events)


def test_startup_constructor_and_destructor_failure_preserves_both_errors(monkeypatch):
    from native_driver import sdk
    lib=sdk.prepare();create=lib.driver_create;destroy=lib.driver_destroy;zeros=sdk.np.zeros;created=[]
    def capture(*args):
        ctx=create(*args);created.append(ctx);return ctx
    def fail_destroy(ctx):raise RuntimeError('constructor_destroy_failed')
    def fail_state(shape,*args,**kwargs):
        if created and shape==(3,23):raise ValueError('constructor_after_allocation_failed')
        return zeros(shape,*args,**kwargs)
    try:
        with monkeypatch.context() as patch:
            patch.setattr(lib,'driver_create',capture);patch.setattr(lib,'driver_destroy',fail_destroy);patch.setattr(sdk.np,'zeros',fail_state)
            with pytest.raises(ExceptionGroup) as caught:MinimalRuntime(configuration(CANDIDATE),workers=False)
        assert [str(e) for e in caught.value.exceptions]==['constructor_after_allocation_failed','constructor_destroy_failed']
        assert len(created)==1 and created[0]
    finally:
        for ctx in created:destroy(ctx)


def test_failed_collision_rearm_and_failed_revoke_leave_no_partial_authority(monkeypatch):
    from types import SimpleNamespace
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt)
        rt.collision_coverage=SimpleNamespace(result=rt.collision_result,coverage_deadline_ns=time.monotonic_ns()+1_000_000_000)
        rt.collision_monitor=SimpleNamespace(ready=True,rearm_after_enable=lambda:False,close=lambda:{})
        monkeypatch.setattr(rt,'_poll_collision',lambda *args,**kwargs:None)
        monkeypatch.setattr(rt.supervisor,'disable_operation',lambda *args,**kwargs:False)
        ack=f.state('y',True)
        assert not ack.accepted and not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
        assert not any(c.grabbed for c in rt.supervisor.channels.values())
        assert rt.plant.support_enabled and rt.native is not None and rt.native.driver.ctx
