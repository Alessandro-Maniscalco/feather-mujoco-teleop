"""Current measured-collision fences: local release and global Stop scope."""
import time
import pytest
from test_runtime import rig,target

@pytest.mark.parametrize('phase',['checker','binding'])
@pytest.mark.parametrize('loss',['release','stop'])
def test_late_revocation_preserves_healthy_peer_scope(rig,monkeypatch,phase,loss):
    rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right');rt.step();f.health()
    original=getattr(rt,'_collision_check' if phase=='checker' else '_bind_interval');called=[]
    def revoke(*args,**kwargs):
        result=original(*args,**kwargs)
        if not called:
            called.append(True)
            ack=f.state('release',False,'left') if loss=='release' else f.state('b',True)
            assert ack.accepted
        return result
    monkeypatch.setattr(rt,'_collision_check' if phase=='checker' else '_bind_interval',revoke)
    rows=[];rt.step(sink=lambda o,g,r,w:rows.append(rt.last_applied_interval))
    assert called and rows and rt.plant.support_enabled and not rt.faults
    modes={a[0]:a[1]for a in rows[0]['axes']}
    assert modes['left']!='pursuit'
    if loss=='release':
        assert rt.supervisor.channels['right'].grabbed
        assert modes['right']=='pursuit',modes
    else:
        assert rt.supervisor.stop_latched and modes['right']!='pursuit'


@pytest.mark.parametrize('loss',['expiry','stop'])
def test_second_change_during_late_rebind_keeps_bounded_braking(rig,monkeypatch,loss):
    rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right');rt.step();f.health()
    original=rt._bind_interval;calls=[]
    def rebind(*args,**kwargs):
        original(*args,**kwargs);calls.append(True)
        if len(calls)==1:assert f.state('release',False,'left').accepted
        elif len(calls)==2:
            if loss=='expiry':time.sleep(.205)
            else:assert f.state('b',True).accepted
    monkeypatch.setattr(rt,'_bind_interval',rebind)
    rows=[];rt.step(sink=lambda o,g,r,w:rows.append(rt.last_applied_interval))
    assert rows and len(calls)<=23 and rt.plant.support_enabled and not rt.faults
    assert all(a[1]!='pursuit'for row in rows for a in row['axes'])
    if loss=='stop':assert rt.supervisor.stop_latched
