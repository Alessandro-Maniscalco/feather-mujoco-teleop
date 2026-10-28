"""Regression witness: rejected re-enable must retain supported native hold setpoint."""
import time
import numpy as np
from runtime import MinimalRuntime,configuration
from transaction_test_support import CANDIDATE,initial
from test_transaction_rearm import prepare_aborted_park


def test_expired_reenable_preserves_supported_native_hold(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);prepare_aborted_park(rt,f)
        native=rt.native;driver=native.driver
        # An allowed 1 mrad measured tracking residual at rest.
        driver.state[0,0]+=0.001
        driver.lib.driver_sync(driver.ctx,driver.state.ctypes.data,rt.plant.revision)
        before=driver.state.copy();original=native.rearm_at_rest
        def delayed():
            result=original();time.sleep(.25);return result
        monkeypatch.setattr(native,'rearm_at_rest',delayed)
        ack=f.state('y',True)
        assert not ack.accepted and not rt.supervisor.operator_enabled and rt.plant.support_enabled
        assert np.array_equal(driver.state,before), (driver.state[0,0],before[0,0])


def test_rejected_final_ack_restores_supported_hold_and_controls(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);prepare_aborted_park(rt,f)
        native=rt.native;driver=native.driver
        driver.state[0,0]+=0.001
        driver.lib.driver_sync(driver.ctx,driver.state.ctypes.data,rt.plant.revision)
        before=driver.state.copy();ctrl=rt.plant.data.ctrl.copy()
        body,wheels=rt.body,rt.wheels
        before_hold=rt.plant._body_hold;before_interval=rt.plant._interval_reference
        def refuse(kind,source,frame,commit=True):
            return rt._final_transaction(kind,source,frame,False)
        f.dispatch.final_transaction_handler=refuse
        ack=f.state('y',True)
        assert not ack.accepted and not rt.supervisor.operator_enabled and rt.plant.support_enabled
        assert rt.native is native and np.array_equal(driver.state,before)
        assert rt.body is body and rt.wheels is wheels
        assert rt.plant._body_hold is before_hold and rt.plant._interval_reference is before_interval
        assert np.array_equal(rt.plant.data.ctrl,ctrl)


def test_newer_native_stop_cannot_be_erased_by_rearm_rollback():
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);native=rt.native
        assert native.rearm_at_rest()
        native.driver.signal(stop=True)
        assert not native.rollback_rearm()
        assert not native.driver.rearm_at_rest(False)


def test_newer_native_numerical_fault_survives_rearm_rollback():
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        initial(rt);native=rt.native;driver=native.driver
        assert native.rearm_at_rest()
        rt.plant.data.qvel[rt.plant.body_dofs[0]]=2.
        row=driver.run(steps=1);assert row['fault']&~128
        assert not native.rollback_rearm()
        assert driver.lib.driver_fault(driver.ctx)&~128


def test_new_supervisor_stop_is_not_undone_by_expired_rearm(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);prepare_aborted_park(rt,f);native=rt.native
        original=native.rearm_at_rest;initial_generation=rt.supervisor.stop_generation
        def stop_after_rearm():
            ok=original();assert f.state('b',True).accepted
            return ok
        monkeypatch.setattr(native,'rearm_at_rest',stop_after_rearm)
        ack=f.state('y',True)
        assert not ack.accepted and rt.supervisor.stop_latched
        assert rt.supervisor.stop_generation==initial_generation+1
        assert not rt.supervisor.operator_enabled and rt.plant.support_enabled
        rt.native.flush()
        assert not native.driver.rearm_at_rest(False)


def test_commit_exception_rolls_back_supported_native_hold(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);prepare_aborted_park(rt,f);native=rt.native
        native.driver.state[0,0]+=0.001
        native.driver.lib.driver_sync(native.driver.ctx,native.driver.state.ctypes.data,rt.plant.revision)
        before=native.driver.state.copy();ctrl=rt.plant.data.ctrl.copy();body=rt.body
        def fail():raise RuntimeError('injected_rearm_commit')
        monkeypatch.setattr(native,'commit_rearm',fail)
        import pytest
        with pytest.raises(RuntimeError,match='injected_rearm_commit'):f.state('y',True)
        assert not rt.supervisor.operator_enabled and rt.plant.support_enabled
        assert np.array_equal(native.driver.state,before) and rt.body is body
        assert np.array_equal(rt.plant.data.ctrl,ctrl)


def test_failed_native_rollback_fences_authority_and_reports_fault(monkeypatch):
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        f=initial(rt);prepare_aborted_park(rt,f);native=rt.native
        original=native.rearm_at_rest
        def interrupted():
            ok=original();native.driver.signal(stop=True);time.sleep(.25);return ok
        monkeypatch.setattr(native,'rearm_at_rest',interrupted)
        ack=f.state('y',True)
        assert not ack.accepted and not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
        assert any(x['reason']=='native_rearm_rollback_unavailable' for x in rt.faults)
        assert not native.driver.rearm_at_rest(False)


def test_newer_native_collision_fault_survives_rearm_rollback():
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        initial(rt);native=rt.native;driver=native.driver
        assert native.rearm_at_rest()
        driver.set_collision_coverage(0)
        row=driver.run(steps=1);assert row['fault']&128
        assert not native.rollback_rearm()
        assert driver.lib.driver_fault(driver.ctx)&128
