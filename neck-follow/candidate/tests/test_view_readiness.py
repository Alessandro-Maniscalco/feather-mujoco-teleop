"""No control HTTP publication before its actual native data consumer is ready."""
from pathlib import Path
import sys,time
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import data_rebuild as m
from teleop_v2.shared_slot import SharedFlag
from teleop_v2.loopback import ActionSender
from teleop_v2.operator_link import OperatorEndpoint
from teleop_v2.decoded_rgb import DecodedRgbReceiver
import operator_view

def test_view_constructor_remains_offline_until_native_ready_without_blocking_owner(monkeypatch):
    calls=[];ready=SharedFlag()
    class View:
        def __init__(self,*a,**kw):calls.append('constructed')
        def close(self):calls.append('closed')
    monkeypatch.setattr(m,'OperatorView',View)
    task=m.ViewStart(None,{}, {},{},native_ready=ready,deadline_ns=time.monotonic_ns()+1_000_000_000)
    try:
        for _ in range(20):assert task.take()is None
        time.sleep(.025);assert not calls and task.thread.is_alive()
        ready.set();task.thread.join(1)
        result=task.take();assert type(result)is View and task.native_ready_observed_ns is not None
        assert task.close()['complete']and calls==['constructed'];result.close()
    finally:task.close()

@pytest.mark.parametrize('finish',['cancel','deadline'])
def test_no_view_or_control_endpoint_escapes_an_unready_native_consumer(monkeypatch,finish):
    monkeypatch.setattr(m,'OperatorView',lambda *a,**kw:pytest.fail('unready control HTTP started'))
    task=m.ViewStart(None,{}, {},{},native_ready=SharedFlag(),deadline_ns=time.monotonic_ns()+40_000_000)
    if finish=='cancel':assert task.close()['complete']
    else:task.thread.join(1)
    result=task.take();assert not task.thread.is_alive()
    assert result==dict(phase='cancelled')if finish=='cancel'else result==dict(phase='native_readiness',error_type='TimeoutError')
    assert task.close()['complete']

def test_public_view_boundary_rejects_a_premature_control_endpoint_before_resources_start(monkeypatch):
    import teleop_v2.lifetime as lifetime
    monkeypatch.setattr(lifetime,'ensure_owned_scope',lambda:None)
    assets={'/':(b'page','text/html')};_,module=operator_view.client_identity(assets,verify=False)
    assets['/client-build.mjs']=(module,'text/javascript')
    endpoint=OperatorEndpoint(None,None,None,ActionSender(None,None,SharedFlag(),SharedFlag()),None,None)
    with pytest.raises(ValueError,match='native_control_reader_not_ready'):
        operator_view.OperatorView(DecodedRgbReceiver(None),assets,dict(model='model',mount='mount',profile='profile'),control=dict(bootstrap={},endpoint=endpoint))
