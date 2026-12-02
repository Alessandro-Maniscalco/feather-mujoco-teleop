"""Operator-view lifecycle/logging faults, with no codec, model or real socket."""
from pathlib import Path
from queue import Empty
from types import SimpleNamespace
import sys,threading,time

import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import operator_view

EXPECTED={'model':'model','mount':'camera','profile':'profile'}

class Journal:
    def __init__(self):self.rows=[];self.writer=None;self.failed=False
    def append(self,row):
        if self.writer is None:self.writer=threading.get_ident()
        assert self.writer==threading.get_ident()
        self.rows.append(row);return True
    def offer(self,raw):
        import json
        return self.append(json.loads(raw))
    def note_failure(self):self.failed=True

class Report:
    def put_nowait(self,value):self.value=value

@pytest.mark.parametrize('failed', ['encoder', 'encoding snapshot'])
def test_close_releases_other_resources_after_a_cleanup_failure(failed):
    view=operator_view.OperatorView.__new__(operator_view.OperatorView)
    calls=[]
    def record(name,result=None):
        def call(*args):
            calls.append(name)
            if name==failed:raise OSError(name+' failed')
            return result
        return call

    view.closed=False
    view._stop=SimpleNamespace(set=record('stop'))
    view.process=SimpleNamespace(join=record('join'),is_alive=lambda:False,pid=123,exitcode=0)
    view.report=SimpleNamespace(get_nowait=record('report read',{}),close=record('report close'))
    view.encoder=SimpleNamespace(close=record('encoder',{}))
    view.document_events=SimpleNamespace(receipt=record('notices',{}),close=record('notices close'))
    view.journals={name:SimpleNamespace(snapshot=record(name+' snapshot',{}),close=record(name+' close'))
                   for name in ('encoding','deliveries')}

    with pytest.raises(OSError,match=failed+' failed'):
        view.close()
    assert calls[:3]==['stop','join','report read']
    assert calls[-4:]==['encoding close','deliveries close','notices close','report close']
    assert 'deliveries snapshot' in calls
    assert view.close()=={'already_closed':True}

def test_startup_bind_failure_reports_original_cause_and_unstarted_reader_closes(monkeypatch):
    class Unavailable:
        def __init__(self,*args):raise OSError('owned test address in use')
    monkeypatch.setattr(operator_view,'ThreadingHTTPServer',Unavailable)
    stop,ready,report=threading.Event(),threading.Event(),Report()
    with pytest.raises(OSError,match='owned test address in use'):
        operator_view._view_loop(None,{},EXPECTED,17890,stop,ready,report)
    assert stop.is_set() and not ready.is_set()
    assert report.value['reader_closed'] and 'owned test address in use' in report.value['failure']

def test_full_diagnostic_buffers_do_not_stop_live_pixel_consumption(monkeypatch):
    stop,ready,report=threading.Event(),threading.Event(),Report()
    class Server:
        def __init__(self,*args):pass
        def handle_request(self):time.sleep(.001)
        def server_close(self):pass
    class Frame:
        def __init__(self,number):self.number=number
        def packet(self):return b'bounded encoded packet'
        def metadata(self):return {'capture':{'model_hash':'model','mount_hash':'camera',
            'reference':{'epoch':'epoch','frame_id':self.number,'profile_hash':'profile'},
            'source':{'clock_epoch':'robot','original_ns':str(self.number)}}}
    class Receiver:
        number=0
        def get_nowait(self):
            self.number+=1
            if self.number>4100:stop.set();raise Empty
            return Frame(self.number)
    monkeypatch.setattr(operator_view,'ThreadingHTTPServer',Server)
    operator_view._view_loop(Receiver(),{},EXPECTED,17890,stop,ready,report)
    assert report.value['failure'] is None
    assert report.value['received']==4100 and report.value['reader_closed']
    assert len(report.value['encoding_ns'])==4096
    assert report.value['encoding_samples_dropped']==4

def test_streamed_encoding_retains_every_original_beyond_the_old_buffer(monkeypatch):
    stop,ready,report=threading.Event(),threading.Event(),Report()
    class Server:
        def __init__(self,*args):pass
        def handle_request(self):time.sleep(.001)
        def server_close(self):pass
    class Frame:
        encoding_ns=17
        def __init__(self,number):self.number=number
        def packet(self):return b'bounded encoded packet'
        def metadata(self):return {'capture':{'model_hash':'model','mount_hash':'camera',
            'reference':{'epoch':'epoch','frame_id':self.number,'profile_hash':'profile'},
            'source':{'clock_epoch':'robot','original_ns':str(self.number)}}}
    class Receiver:
        number=0
        def get_nowait(self):
            self.number+=1
            if self.number>4200:stop.set();raise Empty
            return Frame(self.number)
    journals={name:Journal()for name in ('encoding','deliveries')}
    monkeypatch.setattr(operator_view,'ThreadingHTTPServer',Server)
    operator_view._view_loop(Receiver(),{},EXPECTED,17890,stop,ready,report,journals=journals)
    assert report.value['received']==4200 and report.value['encoding_samples_dropped']==0
    assert len(report.value['encoding_ns'])==64 and len(journals['encoding'].rows)==4200
    assert journals['encoding'].rows[0]['original_ns']=='1'
    assert journals['encoding'].rows[-1]['reference']['frame_id']==4200
    assert report.value['reader_closed']and report.value['delivery_observer_closed']

def test_concurrent_http_delivery_has_one_ordered_original_writer_and_quiescent_teardown(monkeypatch):
    import concurrent.futures,json,socket,urllib.request
    from queue import Queue
    original=operator_view.ThreadingHTTPServer;bound=Queue()
    class EphemeralServer(original):
        def __init__(self,address,handler):
            super().__init__(('127.0.0.1',0),handler);bound.put(self.server_address)
    class Frame:
        def packet(self):return b'actual immutable cached packet'
        def metadata(self):return {'capture':{'model_hash':'model','mount_hash':'camera',
            'reference':{'epoch':'epoch','frame_id':1,'profile_hash':'profile'},
            'source':{'clock_epoch':'robot','original_ns':'17'}}}
    class Receiver:
        done=False
        def get_nowait(self):
            if self.done:raise Empty
            self.done=True;return Frame()
    monkeypatch.setattr(operator_view,'ThreadingHTTPServer',EphemeralServer)
    stop,ready,report=threading.Event(),threading.Event(),Report()
    journals={name:Journal()for name in ('encoding','deliveries')}
    thread=threading.Thread(target=operator_view._view_loop,args=(Receiver(),{},EXPECTED,0,stop,ready,report),kwargs={'journals':journals})
    thread.start();address=bound.get(timeout=2);partial=None
    try:
        assert ready.wait(2)
        def fetch(_):
            with urllib.request.urlopen('http://127.0.0.1:'+str(address[1])+'/frame',timeout=2)as response:return response.read()
        with concurrent.futures.ThreadPoolExecutor(3)as pool:assert all(pool.map(fetch,range(60)))
        # A partial request cannot hold teardown for its two-second timeout.
        partial=socket.create_connection(address,timeout=2);partial.sendall(b'GET /frame HTTP/1.0\r\n')
        time.sleep(.03);began=time.monotonic();stop.set();thread.join(1)
        assert not thread.is_alive()and time.monotonic()-began<1
    finally:
        stop.set();thread.join(2)
        if partial is not None:partial.close()
    rows=journals['deliveries'].rows
    # EOF completes the partial request, but its closed socket cannot receive
    # a frame. Preserve that failed delivery attempt as well as all 60 replies.
    assert len(rows)==61 and [r['observation_index']for r in rows]==list(range(1,62))
    assert sum(r['completed']for r in rows)==60 and not rows[-1]['completed']
    assert all(r['original_ns']=='17'and r['finished_ns']>=r['started_ns']for r in rows)
    assert report.value['handlers_closed']and report.value['delivery_observer_closed']
    assert report.value['delivery_evidence_dropped']==0 and report.value['failure']is None

def test_own_http_endpoint_can_rebind_after_active_close_but_never_share_a_live_listener(monkeypatch):
    import socket,urllib.request
    from queue import Queue
    original=operator_view.ThreadingHTTPServer;bound=Queue()
    class EphemeralServer(original):
        def __init__(self,address,handler):
            super().__init__(('127.0.0.1',0),handler);bound.put(self.server_address)
    class Receiver:
        def get_nowait(self):raise Empty
    monkeypatch.setattr(operator_view,'ThreadingHTTPServer',EphemeralServer)
    stop,ready,report=threading.Event(),threading.Event(),Report()
    thread=threading.Thread(target=operator_view._view_loop,args=(Receiver(),{},EXPECTED,0,stop,ready,report))
    thread.start();address=bound.get(timeout=2)
    try:
        assert ready.wait(2)
        with urllib.request.urlopen('http://127.0.0.1:'+str(address[1])+'/session',timeout=2) as response:
            assert response.read()
        with socket.socket() as probe:
            probe.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
            with pytest.raises(OSError):probe.bind(address)
    finally:stop.set();thread.join(timeout=2)
    assert not thread.is_alive() and report.value['reader_closed']
    with socket.socket() as probe:
        probe.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
        probe.bind(address)
