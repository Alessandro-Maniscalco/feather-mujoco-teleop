"""Actual bounded IPC handoffs under deterministic source/poll schedules."""
from array import array
from fractions import Fraction
import fcntl
from multiprocessing.reduction import ForkingPickler
from pathlib import Path
import queue
import termios
import time

import pytest
from teleop_v2 import loopback
from teleop_v2.atomic_queue import AtomicPipeQueue


def _event(kind,serial,source_ns):
    return {'kind':kind,'id':serial,'source_ns':source_ns,'data':serial.to_bytes(4,'big')}


def _published(channel,pending):
    # The synthetic clock never depends on feeder-thread scheduling. Each
    # pending small production-queue message must physically reach its pipe
    # before the next scheduled nonblocking production poll is performed.
    expected=sum(4+len(ForkingPickler.dumps(channel._freeze(row))) for row in pending)
    fd=channel._queue._reader.fileno()
    assert expected<=fcntl.fcntl(fd,fcntl.F_GETPIPE_SZ)
    deadline=time.monotonic()+1
    while True:
        amount=array('i',[0]);fcntl.ioctl(fd,termios.FIONREAD,amount,True)
        if amount[0]==expected:return
        assert amount[0]<expected and time.monotonic()<deadline
        time.sleep(.0001)


def _close_queues(channels,pending):
    for name,channel in channels.items():
        _published(channel,pending[name])
        for expected in pending[name]:assert channel.get_nowait()==expected
        channel.close()
        feeder=channel._queue._thread
        if feeder is not None:
            feeder.join(timeout=1)
            assert not feeder.is_alive()


def replay_control_frames(owner_hz,limit,seconds=2,*,source_hz=60,capacity=32,total_limit=32):
    """Eight distinct ordinary actions and ACKs per60Hz source frame.

    The fake300Hz schedule is exact for60/50/100/33⅓Hz; underlying capacity,
    immutable publication, framing and nonblocking polling are production IPC.
    Tiny payloads exercise this boundary only, not external action parsing.
    """
    transport=object.__new__(loopback.LoopbackTransport)
    transport.control_poll_limit=limit
    transport.control_handoff_capacity=total_limit;transport.control_lane_policy=None
    transport.channels={name:queue.Queue() for name in ('status','received_stop','received_left','received_right','capture','decoded')}
    actual={name:AtomicPipeQueue(capacity) for name in ('received_actions','received_acks')}
    transport.channels.update(actual)
    pending={name:[] for name in actual}
    rejected={name:0 for name in actual};offered={name:0 for name in actual};delivered={name:0 for name in actual}
    high_water={name:0 for name in actual};max_age_ns=0;serial=0
    try:
        for tick in range(seconds*1800):
            now_ns=1_000_000_000+tick*1_000_000_000//1800
            if tick%(1800//source_hz)==0:
                for _ in range(8):
                    serial+=1
                    for name,kind in (('received_actions','action'),('received_acks','ack')):
                        row=_event(kind,serial,now_ns);offered[name]+=1
                        try:actual[name].put_nowait(row)
                        except queue.Full:rejected[name]+=1
                        else:pending[name].append(row)
                        high_water[name]=max(high_water[name],len(pending[name]))
            if tick%(1800//owner_hz)==0:
                for name,channel in actual.items():_published(channel,pending[name])
                rows=transport.poll()
                for row in rows:
                    name='received_actions' if row['kind']=='action' else 'received_acks'
                    assert row==pending[name].pop(0)
                    max_age_ns=max(max_age_ns,now_ns-row['source_ns'])
                    delivered[name]+=1
                assert all(actual[name].qsize()==len(pending[name]) for name in actual)
        return {'source_hz':source_hz,'events_per_frame_per_stream':8,'owner_hz':owner_hz,'limit':limit,
            'seconds':seconds,'offered':offered,'delivered':delivered,'rejected':rejected,'high_water':high_water,
            'pending_at_end':{name:len(rows) for name,rows in pending.items()},'maximum_delivery_age_ns':max_age_ns,
            'capacity_per_stream':capacity,'byte_timestamp_order_preserved':True}
    finally:_close_queues(actual,pending)


@pytest.mark.parametrize('period_ns,owner_hz,expected_limit',[(10_000_000,100,8),(20_000_000,50,16),(30_000_000,Fraction(100,3),16)])
def test_selected_period_sustains_60hz_eight_action_frames_without_loss(period_ns,owner_hz,expected_limit):
    limit=loopback.control_poll_limit(period_ns)
    assert limit==expected_limit
    result=replay_control_frames(owner_hz,limit)
    assert result['rejected']=={'received_actions':0,'received_acks':0}
    assert result['maximum_delivery_age_ns']<=period_ns
    assert max(result['high_water'].values())<=16
    assert result['byte_timestamp_order_preserved']


@pytest.mark.parametrize('period_ns,limit',[(10_000_000,8),(20_000_000,16),(30_000_000,16)])
def test_full_burst_keeps_stop_first_and_shared_32_control_capacity(period_ns,limit):
    transport=object.__new__(loopback.LoopbackTransport)
    transport.control_poll_limit=loopback.control_poll_limit(period_ns)
    transport.control_handoff_capacity=32;transport.control_lane_policy=None
    transport.channels={name:queue.Queue() for name in ('status','received_left','received_right','capture','decoded')}
    actual={name:AtomicPipeQueue(1 if name=='received_stop' else 32) for name in ('received_stop','received_actions','received_acks')}
    transport.channels.update(actual)
    pending={name:[] for name in actual}
    try:
        for name,kind,count in (('received_stop','stop',1),('received_actions','action',32),('received_acks','ack',32)):
            for serial in range(count):
                row=_event(kind,serial,1_000_000_000+serial);actual[name].put_nowait(row);pending[name].append(row)
            _published(actual[name],pending[name])
        rows=transport.poll()
        assert rows[0]['kind']=='stop'
        assert len(rows)<=32
        assert sum(row['kind']=='action' for row in rows)==limit
        assert sum(row['kind']=='ack' for row in rows)==min(limit,31-limit)
        for row in rows:
            name={'stop':'received_stop','action':'received_actions','ack':'received_acks'}[row['kind']]
            assert row==pending[name].pop(0)
        assert len(pending['received_acks'])==32-min(limit,31-limit)
    finally:_close_queues(actual,pending)


@pytest.mark.parametrize('invalid',[True,None,0,1,10_000_000.,15_000_000,35_000_000,'20000000'])
def test_unqualified_poll_period_refuses_before_directory_or_ipc(tmp_path,invalid):
    target=tmp_path/'route'
    with pytest.raises(ValueError,match='qualified executor period'):
        loopback.LoopbackTransport(target,executor_period_ns=invalid)
    assert not target.exists()


@pytest.mark.parametrize('source_hz',[72,90])
def test_declared_xr_lane_sustains_native_display_rate_with_original_bytes_and_times(source_hz):
 policy=loopback.XR_CONTROL_POLICY
 assert loopback.control_channel_capacity('received_actions',policy)==64
 assert loopback.control_channel_capacity('send_acks',policy)==512
 assert loopback.control_channel_capacity('received_stop',policy)==8
 result=replay_control_frames(Fraction(100,3),loopback.control_poll_limit(30_000_000,policy),
     source_hz=source_hz,capacity=64,total_limit=64)
 assert result['rejected']=={'received_actions':0,'received_acks':0}
 assert result['maximum_delivery_age_ns']<=30_000_000


def test_old_60hz_lane_reproduces_overload_when_unqualified_90hz_frames_are_offered():
 result=replay_control_frames(Fraction(100,3),16,source_hz=90)
 assert any(result['rejected'].values())


@pytest.mark.parametrize('policy',[True,False,'unknown'])
def test_unqualified_lane_never_silently_selects_more_work(policy):
 with pytest.raises(ValueError):loopback.control_poll_limit(30_000_000,policy)
 with pytest.raises(ValueError):loopback.control_channel_capacity('send_actions',policy)


def test_xr_lane_does_not_change_an_undeclared_owner_period():
 with pytest.raises(ValueError):loopback.control_poll_limit(20_000_000,loopback.XR_CONTROL_POLICY)


def test_end_cycle_control_read_preserves_original_fifo_and_leaves_pose_and_decode_slots():
    transport=object.__new__(loopback.LoopbackTransport)
    transport.control_poll_limit=32;transport.control_handoff_capacity=64
    transport.channels={name:queue.Queue()for name in('status','received_stop','received_actions','received_acks',
        'received_left','received_right','capture','decoded')}
    for serial in range(12):transport.channels['received_actions'].put(_event('action',serial,1929963891033069+serial))
    for name in('received_left','received_right','decoded','capture'):
        transport.channels[name].put(_event(name,99,1929963891033069))
    # Exact observed V60 native receipt: no receipt-time renewal is permitted.
    rows=transport.poll(controls_only=True)
    assert [row['id']for row in rows if row['kind']=='action']==list(range(8))
    assert rows[0]['source_ns']==1929963891033069
    assert transport.channels['received_actions'].qsize()==4
    assert all(transport.channels[name].qsize()==1 for name in('received_left','received_right','decoded'))
    assert transport.channels['capture'].empty()
    rest=transport.poll()
    assert [row['id']for row in rest if row['kind']=='action']==list(range(8,12))


def test_priority_stop_uses_the_same_finite_eight_event_end_cycle_budget():
    transport=object.__new__(loopback.LoopbackTransport)
    transport.control_poll_limit=32;transport.control_handoff_capacity=64
    transport.channels={name:queue.Queue()for name in('status','received_stop','received_actions','received_acks',
        'received_left','received_right','capture','decoded')}
    for serial in range(8):transport.channels['received_stop'].put(_event('stop',serial,100+serial))
    transport.channels['received_actions'].put(_event('action',100,200))
    assert [row['kind']for row in transport.poll(controls_only=True)]==['stop']*8
    assert transport.channels['received_actions'].qsize()==1
