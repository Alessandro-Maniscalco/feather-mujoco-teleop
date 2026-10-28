import pytest
from transaction_test_support import CANDIDATE,rig,initial,prepare_recovery,HAZARD,observe,check_reader

def test_recovery_commit_keyboard_interrupt_in_actual_supervisor_event(rig,monkeypatch):
    rt,f=rig;old,witness=prepare_recovery(rt,f,monkeypatch)
    previous=rt.supervisor._event
    def interrupt(now,kind,channel,reason,*args,**kwargs):
        if kind=='collision_recovery':raise KeyboardInterrupt('injected_recovery_event_interrupt')
        return previous(now,kind,channel,reason,*args,**kwargs)
    monkeypatch.setattr(rt.supervisor,'_event',interrupt)
    with pytest.raises(KeyboardInterrupt,match='injected_recovery_event_interrupt'):
        f.action('begin_grab','left',presented_frame=f.shown(),selection=witness)
    print('recovery_interrupt',rt.supervisor.operator_enabled,rt.supervisor.calibrated,rt.supervisor.channels['left'].grabbed,rt.collision_hold is not None,rt._pending_transaction)
    assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
    assert not rt.supervisor.channels['left'].grabbed
    assert rt.collision_hold is not None and rt._pending_transaction is None


def test_false_recovery_and_failed_revoke_is_not_retried(rig,monkeypatch):
    rt,f=rig;old,witness=prepare_recovery(rt,f,monkeypatch)
    context=rt._recovery_context;triggered=[False];attempts=[]
    def reject(*args,**kwargs):
        triggered[0]=True
        return False
    def fail_context():
        if triggered[0]:
            attempts.append(len(attempts)+1)
            raise RuntimeError('injected_revoke_context_'+str(attempts[-1]))
        return context()
    monkeypatch.setattr(rt.supervisor,'enable_collision_recovery',reject)
    monkeypatch.setattr(rt,'_recovery_context',fail_context)
    with pytest.raises(RuntimeError,match='injected_revoke_context_1'):
        f.action('begin_grab','left',presented_frame=f.shown(),selection=witness)
    print('revoke_attempts',attempts)
    assert attempts==[1]

