"""Startup allocation failures preserve both original and cleanup exceptions."""
import pytest
from runtime import MinimalRuntime,configuration
from transaction_test_support import CANDIDATE
from native_driver import sdk


def test_interrupted_startup_constructor_destroy_failure_preserves_both_errors(monkeypatch):
    lib=sdk.prepare();create=lib.driver_create;destroy=lib.driver_destroy;zeros=sdk.np.zeros
    primary=KeyboardInterrupt('injected_constructor_interrupt');secondary=RuntimeError('injected_destroy_failure')
    attempts=[];allocated=[]
    def capture(*args):
        ctx=create(*args);allocated.append(ctx);return ctx
    def fail_destroy(ctx):attempts.append(ctx);raise secondary
    def fail_state(shape,*args,**kwargs):
        if allocated and shape==(3,23):raise primary
        return zeros(shape,*args,**kwargs)
    try:
        with monkeypatch.context() as patch:
            patch.setattr(lib,'driver_create',capture);patch.setattr(lib,'driver_destroy',fail_destroy);patch.setattr(sdk.np,'zeros',fail_state)
            with pytest.raises(BaseExceptionGroup) as caught:MinimalRuntime(configuration(CANDIDATE),workers=False)
        assert caught.value.exceptions==(primary,secondary) and allocated and attempts==allocated
    finally:
        for ctx in allocated:destroy(ctx)
