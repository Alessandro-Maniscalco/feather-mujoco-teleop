"""Preserve the original B press in priority while acknowledging held levels."""
from dataclasses import replace
import queue
from types import SimpleNamespace
import pytest
from teleop_v2.actions import WireAction, encode_action, decode_action, priority_action
from teleop_v2.domain import GenerationStamp
from teleop_v2.loopback import ActionSender, LoopbackTransport
from teleop_v2.rendering import _offer_latest


def press():
    return WireAction('b','press','sim','operator','global',
        GenerationStamp('session',0,0,'config','model',0,0),0,1_000_000_000,'xr',
        pressed=True,edge_generation=1,edge_source_ns=1_000_000_000)


def sender():
    flag=SimpleNamespace(is_set=lambda:False)
    return ActionSender(queue.Queue(32),queue.Queue(8),flag,flag)


def test_later_held_samples_cannot_replace_original_press_or_change_its_time():
    send=sender();event=press();first=encode_action(event)
    assert send(first)
    for i in range(1,4):
        sample=replace(event,action_id='held'+str(i),sequence=i,source_time_ns=event.source_time_ns+i*16_666_667)
        assert send(encode_action(sample))
    assert send.priority.get_nowait()==first
    updates=[decode_action(send.ordinary.get_nowait()) for _ in range(3)]
    assert [x.sequence for x in updates]==[1,2,3]
    assert all(x.edge_source_ns==event.source_time_ns for x in updates)


def test_b_press_and_original_timestamp_retry_ignore_full_ordinary_queue():
    send=sender()
    for _ in range(32):send.ordinary.put_nowait(b'blocked ordinary message')
    event=press();raw=encode_action(event)
    assert send(raw) and send(raw)
    assert send.priority.get_nowait()==raw
    assert send.priority.get_nowait()==raw
    later=encode_action(replace(event,sequence=1,action_id='held',source_time_ns=event.source_time_ns+1))
    assert not send(later) and send.priority.empty()


@pytest.mark.parametrize('kind,pressed,source_offset,expected',[
    ('b',True,0,True),('b',True,1,False),('b',False,0,False),('grip',True,0,False),('stop',None,1,True)])
def test_priority_classification_preserves_explicit_stop_and_original_edge(kind,pressed,source_offset,expected):
    event=press()
    if kind=='stop':
        event=replace(event,action_type=kind,pressed=None,edge_generation=None,edge_source_ns=None)
    else:event=replace(event,action_type=kind,pressed=pressed,channel='left' if kind=='grip' else 'global')
    event=replace(event,source_time_ns=event.source_time_ns+source_offset)
    assert priority_action(decode_action(encode_action(event))) is expected


def test_60hz_b_levels_and_50hz_owner_preserve_all_120_acknowledgeable_identities():
    # Logical schedule only; original production AtomicPipeQueue reproduction
    # is retained separately. This test also checks the full original bytes.
    send=sender();transport=LoopbackTransport.__new__(LoopbackTransport)
    transport.control_poll_limit=16
    transport.control_handoff_capacity=32;transport.control_lane_policy=None
    transport.channels={name:queue.Queue(1 if name=='received_stop' else 32) for name in
        ('status','received_stop','received_actions','received_acks','received_left','received_right','capture','decoded')}
    received=[];offered=[]
    for tick in range(600):
        if tick%5==0:
            n=tick//5;event=replace(press(),action_id='sample'+str(n),sequence=n,source_time_ns=1_000_000_000+tick*10_000_000//3)
            raw=encode_action(event);offered.append(raw);assert send(raw)
            target='received_stop' if priority_action(event) else 'received_actions'
            packet=(send.priority if priority_action(event) else send.ordinary).get_nowait()
            if target=='received_stop':assert _offer_latest(transport.channels[target],{'kind':'action','data':packet})
            else:transport.channels[target].put_nowait({'kind':'action','data':packet})
        if tick%6==0:received.extend(row['data'] for row in transport.poll())
    received.extend(row['data'] for row in transport.poll())
    assert received==offered and len(received)==120
