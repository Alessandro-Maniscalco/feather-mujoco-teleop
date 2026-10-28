"""Actual staged owner close and preview with injected native cleanup errors."""
from types import SimpleNamespace as NS
import sys
import pytest
import preview
from test_runtime import rig
from test_preview_partial_startup import staged,read


def attach(owner,monkeypatch,*,worker_failure=False):
    attempts=[];error=RuntimeError('native_close_before_destroy');second=RuntimeError('worker_left_close_failed')
    native=owner.native;real_close=native.close
    def native_close():attempts.append('native');raise error
    def component(name,result=None,fail=None):
        def close():
            attempts.append(name)
            if fail is not None:raise fail
            return result if result is not None else {'exit_code':0,'forced':False}
        return NS(close=close)
    monkeypatch.setattr(native,'close',native_close)
    monkeypatch.setattr(owner,'arm_recovery',component('recovery',{'complete':True}))
    monkeypatch.setattr(owner,'workers',{'left':component('left',fail=second if worker_failure else None),'right':component('right')})
    monkeypatch.setattr(owner,'collision_monitor',component('collision'))
    return attempts,error,second,native,real_close

def release_known(owner,native,real_close):
    # This test's injection raises before destroying the context. Production
    # cannot assume that and must not retry an uncertain destructor.
    real_close()
    if owner.native is native:owner.native=None

def test_owner_attempts_every_close_preserves_original_and_never_retries(rig,monkeypatch):
    owner,_=rig
    with monkeypatch.context() as m:
        attempts,error,second,native,real_close=attach(owner,m,worker_failure=True)
        try:
            with pytest.raises(RuntimeError) as caught:owner.close()
            assert caught.value is error
            assert attempts==['native','recovery','left','right','collision']
            assert owner.closed and owner.cleanup['native_context']['status']=='uncertain_not_retried'
            assert owner.cleanup['native_context']['error']==repr(error)
            assert owner.cleanup['cleanup_failures']==[{'component':'native_context','error':repr(error)},{'component':'left','error':repr(second)}]
            repeat=owner.close()
            assert repeat is owner.cleanup and attempts==['native','recovery','left','right','collision']
            print('owner_close_failure',owner.cleanup,'attempts',attempts)
        finally:release_known(owner,native,real_close)

def test_actual_preview_reports_owner_uncertainty_after_real_owner_close(rig,staged,monkeypatch):
    owner,_=rig
    with monkeypatch.context() as m:
        attempts,error,_,native,real_close=attach(owner,m)
        m.setattr(sys.modules['runtime'],'MinimalRuntime',lambda *a,**kw:owner)
        m.setattr(sys.modules['records'],'MINIMAL_MOTION_POLICIES',{owner.configuration.motion_policy})
        m.setattr(owner.supervisor,'connect',lambda *a,**kw:True)
        m.setattr(owner.supervisor,'stop',lambda *a,**kw:True)
        m.setattr(owner,'at_rest',lambda *a:True)
        m.setattr(owner,'step',lambda **kw:dict(fake_metric=1))
        try:
            assert preview.main()==1
            result=read(staged)
            assert attempts==['native','recovery','left','right','collision']
            assert result['workers']['native_context']=={'status':'uncertain_not_retried','error':repr(error)}
            assert result['workers']['cleanup_failures']==[{'component':'native_context','error':repr(error)}]
            assert 'workers:'+repr(error) in result['cleanup_errors']
            assert {'records','recorder','journals'}.issubset(staged.closed)
            print('preview_owner_cleanup',result['workers'],'cleanup_errors',result['cleanup_errors'])
        finally:release_known(owner,native,real_close)

@pytest.mark.parametrize('after_destroy',[False,True])
def test_close_error_before_or_after_real_destruction_is_never_retried(rig,monkeypatch,after_destroy):
    owner,_=rig;native=owner.native;real_close=native.close;calls=[];error=RuntimeError('native_close_after_destroy' if after_destroy else 'native_close_before_destroy')
    def fail():
        calls.append('close')
        if after_destroy:real_close()
        raise error
    with monkeypatch.context() as m:
        m.setattr(native,'close',fail)
        try:
            with pytest.raises(RuntimeError) as caught:owner.close()
            assert caught.value is error and owner._uncertain_native is native
            assert owner.cleanup['native_context']=={'status':'uncertain_not_retried','error':repr(error)}
            assert (native.driver.ctx is None)==after_destroy
            assert owner.close() is owner.cleanup and calls==['close']
            print('destruction_boundary',after_destroy,owner.cleanup['native_context'])
        finally:
            if not after_destroy:real_close()


def test_incomplete_recovery_still_attempts_every_worker_and_collision(rig,monkeypatch):
    owner,_=rig;attempts=[]
    def component(name,value):
        def close():attempts.append(name);return value
        return NS(close=close)
    with monkeypatch.context() as m:
        m.setattr(owner,'arm_recovery',component('recovery',{'complete':False}))
        m.setattr(owner,'workers',{'left':component('left',{'exit_code':0}),'right':component('right',{'exit_code':0})})
        m.setattr(owner,'collision_monitor',component('collision',{'exit_code':0}))
        with pytest.raises(RuntimeError,match='arm_worker_recovery_shutdown_incomplete'):owner.close()
        assert attempts==['recovery','left','right','collision']
        assert owner.recovery_cleanup=={'complete':False}
        assert owner.cleanup['cleanup_failures']==[{'component':'arm_recovery','error':"RuntimeError('arm_worker_recovery_shutdown_incomplete')"}]
        assert owner.close() is owner.cleanup
        print('incomplete_recovery_receipt',owner.cleanup)


def test_real_child_workers_are_retired_after_native_close_failure(monkeypatch):
    from runtime import MinimalRuntime,configuration
    from native_execution import NativeExecution
    from test_runtime import CANDIDATE
    import time
    owner=MinimalRuntime(configuration(CANDIDATE),workers=True)
    native=None
    try:
        assert owner.plant.enable_support()
        native=owner.native=NativeExecution(owner);real_close=native.close
        children=[w.process for w in owner.workers.values()]+[owner.collision_monitor.worker.process]
        assert all(p.pid for p in children)
        error=RuntimeError('native_close_before_destroy')
        with monkeypatch.context() as m:
            def fail():raise error
            m.setattr(native,'close',fail)
            with pytest.raises(RuntimeError) as caught:owner.close()
            assert caught.value is error
        assert all(not p.is_alive() for p in children)
        assert all(name in owner.cleanup for name in ('left','right','collision'))
        assert owner.cleanup['native_context']['status']=='uncertain_not_retried'
        print('real_child_cleanup',[(p.pid,p.exitcode) for p in children],owner.cleanup['native_context'])
        real_close() # Known injected failure preceded native destruction.
        native=None
    finally:
        if not owner.closed:owner.close()
        if native is not None and native.driver.ctx:native.close()
