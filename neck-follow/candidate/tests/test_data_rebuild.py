"""Resource ownership controls; fake factories do not certify real process cost."""
from pathlib import Path
import json
import sys
import threading
import time

import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import data_rebuild as m

def rig(monkeypatch,*,block=False,fail_transport=False,fail_old_view=False,wait_requires_drain=False):
    calls=[];entered=threading.Event();release=threading.Event()
    class Part:
        def __init__(self,name):self.name=name;self.closed=0
        def close(self):
            self.closed+=1;calls.append('close:'+self.name)
            if self.name=='old-view'and fail_old_view:raise OSError('synthetic-private-marker')
            return dict(name=self.name,closed=self.closed)
    class Renderer(Part):
        def __init__(self,xml,model_hash,profile,**kwargs):
            assert type(profile)is m.StereoProfile
            super().__init__('new-renderer');calls.append('renderer');self.process=type('P',(),dict(pid=101))();self.profile=profile
        def export_frame_channel(self):return 'owned-frame-channel'
    class Transport(Part):
        def __init__(self,*args,**kwargs):
            super().__init__('new-transport');calls.append('transport');entered.set()
            if block:release.wait(2)
            if fail_transport:raise RuntimeError('synthetic-private-marker')
            self.process=type('P',(),dict(pid=102))();self.server=type('P',(),dict(pid=103))()
        def request_close(self):self.waiter=None;return True
        def wait_close(self):
            self.waiter=threading.get_ident()
            if wait_requires_drain:
                end=time.monotonic()+1
                while not getattr(self,'drained',False)and time.monotonic()<end:time.sleep(.001)
                if not getattr(self,'drained',False):raise TimeoutError('reader_must_progress_before_join')
        def collect_close_events(self):
            assert threading.get_ident()==self.reader and threading.get_ident()!=self.waiter
            self.drained=True;return True
        def finish_close(self):
            assert self.drained and self.waiter==threading.get_ident()
            return self.close()
    class View(Part):pass
    class Timeline:
        def receipt(self):return dict(rows=[dict(sequence=7,original_ns=123)])
        def __iter__(self):return iter([dict(sequence=7,original_ns=123)])
    monkeypatch.setattr(m,'RenderWorker',Renderer);monkeypatch.setattr(m,'LoopbackTransport',Transport)
    monkeypatch.setattr(m,'OperatorView',View);monkeypatch.setattr(m,'FrozenHistory',Timeline)
    old_renderer=Renderer.__new__(Renderer);Part.__init__(old_renderer,'old-renderer')
    old_transport=Transport.__new__(Transport);Part.__init__(old_transport,'old-transport');old_transport.reader=threading.get_ident()
    old=m.RetiredData(old_transport,old_renderer,View('old-view'),Timeline(),dict(epoch='retired'))
    return calls,entered,release,old

def start(tmp_path,old):
    return m.DataRebuild(tmp_path/'case',xml='<mujoco/>',model_hash='model',browser_clock_epoch='new-clock',executor_period_ns=30_000_000,intent_window=True,retired=old)

def finished(task):
    end=time.monotonic()+2
    while task.thread.is_alive()and time.monotonic()<end:
        task.pump();task.thread.join(.002)
    assert not task.thread.is_alive()

def test_all_retired_consumers_close_before_new_creators_and_ownership_transfers_once(monkeypatch,tmp_path):
    calls,_,_,old=rig(monkeypatch);task=start(tmp_path,old);finished(task)
    assert calls==['close:old-view','close:old-transport','close:old-renderer','renderer','transport']
    result=task.take();assert type(result)is m.PreparedData and task.take()is None
    assert task.close()==dict(complete=True)
    assert result.transport.closed==result.renderer.closed==0
    result.transport.close();result.renderer.close()
    assert json.loads((tmp_path/'case/retired-data.json').read_text())['timeline']['rows'][0]['original_ns']==123

def test_owner_polling_continues_while_transport_constructor_waits(monkeypatch,tmp_path):
    calls,entered,release,old=rig(monkeypatch,block=True);task=start(tmp_path,old)
    end=time.monotonic()+1
    while not entered.is_set()and time.monotonic()<end:task.pump();time.sleep(.002)
    assert entered.is_set()
    try:
        for _ in range(20):assert task.take()is None
        assert task.thread.is_alive()
    finally:release.set();finished(task)
    value=task.take();assert type(value)is m.PreparedData
    assert task.close()['complete'];value.transport.close();value.renderer.close()

def test_original_reader_progresses_before_waiting_producer_can_exit(monkeypatch,tmp_path):
    calls,_,_,old=rig(monkeypatch,wait_requires_drain=True);task=start(tmp_path,old);finished(task)
    value=task.take();assert type(value)is m.PreparedData and old.transport.drained
    assert task.close()['complete'];value.transport.close();value.renderer.close()

def test_cancelled_inflight_construction_is_retired_before_result_publication(monkeypatch,tmp_path):
    calls,entered,release,old=rig(monkeypatch,block=True);task=start(tmp_path,old)
    end=time.monotonic()+1
    while not entered.is_set()and time.monotonic()<end:task.pump();time.sleep(.002)
    assert entered.is_set();assert task.close(timeout_s=.001)['complete']is False
    assert task.take()is None
    release.set();finished(task);result=task.take()
    assert result['phase']=='cancelled'
    assert calls[-2:]==['close:new-transport','close:new-renderer']
    assert task.close()['complete']

def test_failed_constructor_cleans_returned_creators_and_redacts_exception_text(monkeypatch,tmp_path):
    calls,_,_,old=rig(monkeypatch,fail_transport=True);task=start(tmp_path,old);finished(task)
    result=task.take();assert result['phase']=='transport'and result['error_type']=='RuntimeError'
    assert calls[-1]=='close:new-renderer'and 'synthetic-private-marker'not in json.dumps(result)
    assert task.close()['complete']

def test_retirement_failure_still_closes_siblings_and_prevents_new_pipeline(monkeypatch,tmp_path):
    calls,_,_,old=rig(monkeypatch,fail_old_view=True);task=start(tmp_path,old);finished(task)
    assert calls==['close:old-view','close:old-transport','close:old-renderer']
    result=task.take();assert result['phase']=='cleanup'and result['errors']==[dict(role='view',error_type='OSError')]
    assert 'synthetic-private-marker'not in json.dumps(result)
    assert task.close()['complete']is False

def test_unclaimed_success_is_closed_without_exposing_a_second_owner(monkeypatch,tmp_path):
    calls,_,_,old=rig(monkeypatch);task=start(tmp_path,old);finished(task)
    assert task.close()['complete']and task.take()is None
    assert calls[-2:]==['close:new-transport','close:new-renderer']

def test_output_failure_is_asynchronous_and_cannot_start_native_children(monkeypatch,tmp_path):
    calls,_,_,old=rig(monkeypatch);(tmp_path/'case').write_text('occupied')
    task=start(tmp_path,old);finished(task);result=task.take()
    assert result['phase']=='output'and result['error_type']=='FileExistsError'
    assert calls==['close:old-view','close:old-transport','close:old-renderer']
    assert task.retired is None and task.close()['complete']

def test_actuator_or_unknown_object_is_never_accepted_as_a_retired_data_owner(monkeypatch):
    _,_,_,old=rig(monkeypatch)
    for fields in [dict(transport=object()),dict(renderer=object()),dict(view=object()),dict(route_timeline=object()),dict(route_metadata=[])]:
        values=dict(transport=old.transport,renderer=old.renderer,view=old.view,route_timeline=old.route_timeline,route_metadata=old.route_metadata);values.update(fields)
        with pytest.raises(ValueError,match='retired_data_owners_only'):m.RetiredData(**values)
