"""Actual local slots and reader roles; no SDK/process/actuation claim."""
from pathlib import Path
import tempfile,threading,time,multiprocessing as mp

import pytest
from teleop_v2.loopback import LoopbackTransport,control_channel_capacity
from teleop_v2.audited_latest import AuditedLatestSlot
from teleop_v2.atomic_queue import AtomicPipeQueue
from teleop_v2.shared_slot import LatestSharedSlot

def transport(tmp_path):
    t=LoopbackTransport.__new__(LoopbackTransport)
    t.closed=False;t.process=t.server=None;t._server_log=None;t._room_credentials=None
    t._stop=threading.Event();t.ready=threading.Event()
    t._direct_client_acks=False;t._operator_endpoint_claimed=False;t._rgb_receiver_claimed=False
    t.intent_window=False;t.direct_frames=False;t.executor_period_ns=30_000_000;t.control_poll_limit=16
    t.control_handoff_capacity=32;t.control_lane_policy=None
    t._ack_offer_rejections=0;t._telemetry=dict(sample_ns=None,native={},rejections={})
    t._private=tempfile.TemporaryDirectory();t.output=tmp_path/'transport';t.output.mkdir()
    t.channels={'status':AtomicPipeQueue(16)}
    for name in('send_stop','received_stop','send_actions','received_actions','send_acks','received_acks'):
        t.channels[name]=AtomicPipeQueue(control_channel_capacity(name))
    for name in('send_left','send_right','received_left','received_right','decoded'):
        kind='decoded'if name=='decoded'else'pose-wire'if name.startswith('send_')else'pose-event'
        t.channels[name]=AuditedLatestSlot(name,kind,65536)
    for name in('frames','capture','telemetry'):t.channels[name]=LatestSharedSlot(65536)
    return t

def call_elsewhere(fn):
    result={}
    def invoke():
        try:result['value']=fn()
        except BaseException as e:result.update(error=e,error_type=type(e).__name__)
    worker=threading.Thread(target=invoke);worker.start();worker.join(2)
    assert not worker.is_alive()
    return result

def cleanup(t):
    for channel in t.channels.values():channel.cancel_join_thread();channel.close()
    t._private.cleanup()

def fill_before_process_exit(channel,ready):
    for index in range(32):channel.put_nowait(dict(index=index,original_ns=time.monotonic_ns(),payload=b'x'*2000))
    ready.set()
    # CPython's exit finalizer must flush all accepted originals.

def test_original_reader_progress_unblocks_real_feeder_exit_without_loss(tmp_path):
    from teleop_v2.shared_slot import SharedFlag
    t=transport(tmp_path);ready=SharedFlag();assert t.poll()==[]
    process=mp.get_context('spawn').Process(target=fill_before_process_exit,args=(t.channels['received_actions'],ready))
    t.process=process;process.start()
    try:
        deadline=time.monotonic()+3
        while not ready.is_set()and time.monotonic()<deadline:time.sleep(.002)
        assert ready.is_set();process.join(.05);assert process.is_alive()
        assert t.request_close()
        receipt=t.wait_close(.5,reader_progress=True)
        assert not receipt['native_forced']and process.exitcode==0
        while not t.collect_close_events():pass
        result=t.finish_close();rows=result['events']
        assert [row['index']for row in rows]==list(range(32))
        assert all(row['payload']==b'x'*2000 for row in rows)
    finally:
        if process.is_alive():process.kill();process.join(1)
        cleanup(t)

def test_partial_close_completes_and_foreign_progress_never_steals_reader(tmp_path):
    t=transport(tmp_path)
    try:
        assert t.poll()==[];assert t.request_close()
        foreign=call_elsewhere(lambda:t.wait_close(reader_progress=True))
        assert foreign['error_type']=='RuntimeError'and str(foreign['error'])=='native_poll_owner_thread'
        result=t.close();assert result['events']==[]and result['owned_ports_closed']
        assert t.close()==dict(already_closed=True)
    finally:cleanup(t)

def test_stop_wait_and_finalization_never_steal_the_original_reader(tmp_path):
    t=transport(tmp_path)
    try:
        assert t.poll()==[]
        original=t.channels['received_left']._reader_thread
        assert t.request_close()
        assert 'error'not in call_elsewhere(t.wait_close)
        early=call_elsewhere(t.finish_close)
        assert early['error_type']=='RuntimeError'and str(early['error'])=='original_reader_not_drained'
        assert not t.channels['received_left']._closed
        assert t.collect_close_events()
        assert t.channels['received_left']._reader_thread==original
        result=call_elsewhere(t.finish_close);assert 'error'not in result
        assert result['value']['events']==[]and result['value']['owned_ports_closed']
        assert t.channels['received_left']._reader_thread==original
        with pytest.raises(RuntimeError,match='native_reader_retired'):t.poll()
        assert t.close()==dict(already_closed=True)
    finally:cleanup(t)

def test_foreign_reader_rejects_before_consuming_any_terminal_status(tmp_path):
    t=transport(tmp_path)
    try:
        assert t.poll()==[];assert t.request_close()
        t.wait_close()
        marker=dict(kind='exact-original-status',original_ns=123)
        t.channels['status'].put_nowait(marker)
        assert t.channels['status']._queue._reader.poll(1)
        foreign=call_elsewhere(t.collect_close_events)
        assert foreign['error_type']=='RuntimeError'and str(foreign['error'])=='native_poll_owner_thread'
        assert t._close_events==[]
        assert not t.collect_close_events()
        assert t.collect_close_events()
        assert t.finish_close()['events']==[marker]
    finally:cleanup(t)

def test_existing_synchronous_close_keeps_all_original_receipt_fields(tmp_path):
    t=transport(tmp_path)
    try:
        assert t.poll()==[]
        value=t.close()
        assert value['native_pid']is value['server_pid']is None
        assert value['native_forced']is value['server_forced']is False
        assert value['room_cleanup']==dict(outcome='server_not_running')
        assert value['control_poll_limit']==16 and value['executor_period_ns']==30_000_000
        assert set(value['latest_handoffs'])=={'send_left','send_right','received_left','received_right','decoded'}
        assert value['owned_ports_closed']and (t.output/'cleanup.json').is_file()
    finally:cleanup(t)
