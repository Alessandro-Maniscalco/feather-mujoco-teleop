"""Exercise owned native allocations and preservation of cleanup errors."""
import pytest
from types import SimpleNamespace
import native_execution
from native_driver import sdk
from runtime import MinimalRuntime,configuration
from test_runtime import CANDIDATE
from test_async_lifecycle_control import fixture_after_worker_startup,wait_ready,ingress_enable


@pytest.mark.parametrize('cleanup_fails',[False,True])
def test_driver_constructor_closes_allocated_context(monkeypatch,cleanup_fails):
    with MinimalRuntime(configuration(CANDIDATE),workers=True) as rt:
        f=fixture_after_worker_startup(rt);wait_ready(rt,f);ingress_enable(rt,f)
        lib=sdk.prepare();create=lib.driver_create;destroy=lib.driver_destroy;zeros=sdk.np.zeros
        allocated=[];attempts=[];destroyed=[]
        def tracked_create(*args):
            ctx=create(*args);allocated.append(ctx);return ctx
        def tracked_destroy(ctx):
            attempts.append(ctx)
            if cleanup_fails:raise RuntimeError('injected destroy failure')
            destroyed.append(ctx);return destroy(ctx)
        def fail_state(shape,*args,**kwargs):
            if shape==(3,23):raise ValueError('injected after driver_create')
            return zeros(shape,*args,**kwargs)
        try:
            with monkeypatch.context() as patch:
                patch.setattr(lib,'driver_create',tracked_create)
                patch.setattr(lib,'driver_destroy',tracked_destroy)
                patch.setattr(sdk.np,'zeros',fail_state)
                if cleanup_fails:
                    with pytest.raises(ExceptionGroup) as caught:sdk.Driver(rt.plant,collision=False)
                    assert [str(e) for e in caught.value.exceptions]==['injected after driver_create','injected destroy failure']
                else:
                    with pytest.raises(ValueError,match='injected after driver_create'):sdk.Driver(rt.plant,collision=False)
            assert len(allocated)==1 and allocated[0] and attempts==allocated
            assert destroyed==([] if cleanup_fails else allocated)
        finally:
            for ctx in allocated:
                if ctx and ctx not in destroyed:destroy(ctx)


@pytest.mark.parametrize('cleanup_fails',[False,True])
def test_native_execution_closes_created_driver(monkeypatch,cleanup_fails):
    closed=[]
    class Driver:
        def __init__(self,*args,**kwargs):pass
        @property
        def execution_artifacts(self):raise ValueError('injected after Driver')
        def close(self):
            closed.append(True)
            if cleanup_fails:raise RuntimeError('injected close failure')
    monkeypatch.setattr(native_execution,'Driver',Driver)
    rt=SimpleNamespace(plant=object(),supervisor=SimpleNamespace(stop_generation=0,_reset_serial=0))
    if cleanup_fails:
        with pytest.raises(ExceptionGroup) as caught:native_execution.NativeExecution(rt)
        assert [str(e) for e in caught.value.exceptions]==['injected after Driver','injected close failure']
    else:
        with pytest.raises(ValueError,match='injected after Driver'):native_execution.NativeExecution(rt)
    assert closed==[True]


def test_keyboard_interrupt_during_initialization_still_closes(monkeypatch):
    closed=[]
    class Driver:
        def __init__(self,*args,**kwargs):pass
        @property
        def execution_artifacts(self):raise KeyboardInterrupt()
        def close(self):closed.append(True)
    monkeypatch.setattr(native_execution,'Driver',Driver)
    with pytest.raises(KeyboardInterrupt):
        native_execution.NativeExecution(SimpleNamespace(plant=object(),supervisor=SimpleNamespace(stop_generation=0,_reset_serial=0)))
    assert closed==[True]
