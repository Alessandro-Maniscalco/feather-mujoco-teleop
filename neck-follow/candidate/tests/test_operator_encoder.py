"""Partial construction must clean only the new owned encoder/view resources."""
from pathlib import Path
from types import SimpleNamespace
import sys
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import operator_rgb_encoder as encoder
import operator_view as view
import teleop_v2.lifetime as lifetime
from teleop_v2.decoded_rgb import DecodedRgbReceiver

EXPECTED=dict(model='model',mount='camera',profile='profile')


@pytest.mark.parametrize('phase',('encoder_constructor','view_spawn'))
def test_failed_view_construction_closes_its_report_and_started_encoder(monkeypatch,phase):
    monkeypatch.setattr(lifetime,'ensure_owned_scope',lambda:None)
    slots=[];created=[];original=view.LatestSharedSlot
    def slot(*a):
        value=original(*a);slots.append(value);return value
    monkeypatch.setattr(view,'LatestSharedSlot',slot)
    class FakeEncoder:
        def __init__(self,*args):
            if phase=='encoder_constructor':raise OSError('encoder startup')
            self.process=SimpleNamespace(pid=123);self.closed=False;created.append(self)
        def receiver(self):return object()
        def close(self):self.closed=True
    class FakeProcess:
        pid=None
        def start(self):raise OSError('view startup')
    monkeypatch.setattr(encoder,'OperatorRgbEncoder',FakeEncoder)
    monkeypatch.setattr(view,'mp',SimpleNamespace(get_context=lambda *a:SimpleNamespace(Process=lambda **k:FakeProcess())))
    with pytest.raises(OSError,match='startup'):view.OperatorView(DecodedRgbReceiver(None),{},EXPECTED)
    assert slots and all(s._closed for s in slots)
    assert phase=='encoder_constructor' or len(created)==1 and created[0].closed


def test_registration_failure_stops_new_encoder_and_closes_both_local_channels(monkeypatch):
    monkeypatch.setattr(lifetime,'ensure_owned_scope',lambda:None)
    def refuse(*args):raise RuntimeError('registration failed')
    monkeypatch.setattr(lifetime,'register_owned_child',refuse)
    resources=[];original_report=encoder.LatestSharedSlot;original_channel=encoder.AuditedLatestSlot
    def report(*a):
        value=original_report(*a);resources.append(value);return value
    def channel(*a):
        value=original_channel(*a);resources.append(value);return value
    class FakeProcess:
        pid=123
        alive=True
        def start(self):pass
        def join(self,timeout):pass
        def is_alive(self):return self.alive
        def kill(self):self.alive=False
    process=FakeProcess()
    monkeypatch.setattr(encoder,'LatestSharedSlot',report);monkeypatch.setattr(encoder,'AuditedLatestSlot',channel)
    monkeypatch.setattr(encoder,'mp',SimpleNamespace(get_context=lambda *a:SimpleNamespace(Process=lambda **k:process)))
    with pytest.raises(RuntimeError,match='registration failed'):encoder.OperatorRgbEncoder(DecodedRgbReceiver(None),EXPECTED)
    assert not process.is_alive() and len(resources)==2 and all(r._closed for r in resources)
