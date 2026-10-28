"""Actual audited SPSC endpoint behind concurrent HTTP-style request threads."""
import base64
from dataclasses import replace
import importlib.util
import json
import os
from pathlib import Path
from queue import Queue,Empty
import sys,threading,time

ROOT=Path(__file__).resolve().parents[1]
MODULE=Path(os.environ.get('TELEOP_GATEWAY_MODULE',ROOT/'tools/operator_gateway.py'))
spec=importlib.util.spec_from_file_location('gateway_under_test',MODULE)
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
from teleop_v2.audited_latest import AuditedLatestSlot
from teleop_v2.loopback import IntentSender
from teleop_v2.operator_link import OperatorEndpoint
from teleop_v2.transport import decode_intent,encode_intent


def test_stop_cancels_pending_clock_request_before_http_handler_quiescence_budget():
    from teleop_v2.operator_link import OperatorEndpoint
    peer=OperatorEndpoint(Queue(),Queue(),Queue(),lambda raw:True,lambda raw:True,Queue())
    gateway=module.OperatorGateway(dict(bootstrap=dict(clock_epoch='test-clock'),endpoint=peer))
    stop=threading.Event();errors=[]
    control=threading.Thread(target=gateway.run,args=(stop,));control.start()
    def request():
        try:gateway.clock('100')
        except BaseException as error:errors.append(type(error))
    thread=threading.Thread(target=request);thread.start()
    try:
        peer.clock_out.get(timeout=2);started=time.monotonic();stop.set();gateway.retire();thread.join(.35)
        assert not thread.is_alive()and time.monotonic()-started<.35
        assert errors==[TimeoutError]
        for call in (lambda:gateway.clock('101'),lambda:gateway.confirm(b'{}'),lambda:gateway.send([])):
            try:call();raise AssertionError('retired gateway admitted a request')
            except ValueError:pass
        assert peer.clock_out.empty()
    finally:stop.set();gateway.retire();thread.join(2);control.join(2)

def test_concurrent_request_threads_use_one_native_pose_writer_and_preserve_original_bytes():
    fixtures=json.loads((ROOT/'operator/camera/test/control-wire-fixtures.json').read_text())
    wire=decode_intent(base64.b64decode(next(row['bytes_b64'] for row in fixtures if row['name']=='intent')))
    wire=replace(wire,channel='left')
    packets=[encode_intent(replace(wire,sequence=n,source_time_ns=wire.source_time_ns+n)) for n in (1,2)]
    left=AuditedLatestSlot('send_left','pose-wire');right=AuditedLatestSlot('send_right','pose-wire')
    stop=threading.Event();ready=threading.Event();first_done=threading.Event();release_first=threading.Event()
    class AckReader:
        def get_nowait(self):raise Empty
    endpoint=OperatorEndpoint(Queue(),Queue(),Queue(),lambda raw:True,IntentSender(left,right,stop,ready),AckReader())
    gateway=module.OperatorGateway(dict(bootstrap={'clock_epoch':'browser-clock'},endpoint=endpoint))
    reader=threading.Thread(target=gateway.run,args=(stop,));reader.start()
    results=[];request_threads=[]
    def send(index):
        request_threads.append(threading.get_ident())
        result=gateway.send([dict(kind='intent',bytes=base64.b64encode(packets[index]).decode())])
        results.append((index,result))
        if index==0:first_done.set();release_first.wait(2)
    first=threading.Thread(target=send,args=(0,));second=threading.Thread(target=send,args=(1,))
    try:
        first.start();assert first_done.wait(2)
        second.start();second.join(2);assert not second.is_alive()
        assert sorted(results)==[(0,[True]),(1,[True])]
        assert left.get_nowait()==packets[-1]
        assert left._writer_thread not in request_threads
        assert gateway.failure is None
    finally:
        release_first.set();stop.set();first.join(2)
        if second.ident is not None:second.join(2)
        reader.join(2);assert not reader.is_alive()
        left.close();right.close()


def test_selected_original_window_reaches_native_sender_with_exact_latest_bytes():
    from test_ingress_history import setup
    from teleop_v2.intent_window import POLICY,decode
    _,_,_,_,parsed=setup();history=[base64.b64encode(p.raw).decode() for p in parsed[-3:]]
    offered=[];stop=threading.Event()
    class AckReader:
        def get_nowait(self):raise Empty
    endpoint=OperatorEndpoint(Queue(),Queue(),Queue(),lambda raw:True,lambda raw:offered.append(raw) or True,AckReader())
    gateway=module.OperatorGateway(dict(bootstrap={'clock_epoch':'xr','intent_window_policy':POLICY},endpoint=endpoint))
    reader=threading.Thread(target=gateway.run,args=(stop,));reader.start()
    packet=dict(kind='intent',bytes=history[-1],history=history)
    try:
        assert gateway.send([packet])==[True]
        assert [p.raw for p in decode(offered[-1])]==[p.raw for p in parsed[-3:]]
        for change in ({'history':[]},{'history':history*2},{'bytes':history[0]},
                       {'kind':'action'},{'history':['!badbase64']}):
            import pytest
            with pytest.raises(ValueError):gateway.send([{**packet,**change}])
        gateway.bootstrap.pop('intent_window_policy')
        import pytest
        with pytest.raises(ValueError):gateway.send([packet])
    finally:
        stop.set();reader.join(2);assert not reader.is_alive()
