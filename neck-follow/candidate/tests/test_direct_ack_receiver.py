"""Direct native-to-client ACK return; no authority is granted by the adapter."""
from pathlib import Path
import queue
import sys
import time

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from source_process import ProcessActions
from teleop_v2.actions import WireAck, decode_action, encode_ack
from teleop_v2.atomic_queue import AtomicPipeQueue
from teleop_v2.loopback import ClientAckReceiver, LoopbackTransport
from test_source_process import BOOTSTRAP, CaptureSender, drain, until


def transport():
    route=object.__new__(LoopbackTransport)
    route.closed=False;route._direct_client_acks=False;route._control_poll_started=False
    route.control_poll_limit=16
    route.control_handoff_capacity=32;route.control_lane_policy=None
    route.channels={name:queue.Queue(maxsize=32) for name in ('status','received_stop','received_actions',
        'received_acks','received_left','received_right','capture','decoded')}
    return route


def test_claimed_endpoint_has_one_reader_and_preserves_native_sender_and_bytes():
    route=transport();receiver=route.claim_client_ack_receiver()
    event={'kind':'ack','participant_id':'authenticated-server','data':b'original-wire','received_ns':123}
    route.channels['received_acks'].put_nowait(event)
    route.channels['received_actions'].put_nowait({'kind':'action'})
    assert route.poll()==[{'kind':'action'}]
    assert route.channels['received_acks'].qsize()==1
    assert receiver.get_nowait()==('authenticated-server',b'original-wire')
    with pytest.raises(queue.Empty):receiver.get_nowait()
    with pytest.raises(RuntimeError):route.claim_client_ack_receiver()


@pytest.mark.parametrize('state',['closed','polled','claimed'])
def test_receiver_cannot_be_reassigned_after_poll_or_close(state):
    route=transport()
    if state=='closed':route.closed=True
    elif state=='polled':route.poll()
    else:route.claim_client_ack_receiver()
    with pytest.raises(RuntimeError):route.claim_client_ack_receiver()


@pytest.mark.parametrize('event',[None,{}, {'kind':'action','data':b'x'}, {'kind':'ack','data':'text'}])
def test_malformed_owned_envelope_fails_without_client_receipt(event):
    channel=queue.Queue();channel.put(event)
    with pytest.raises(ValueError):ClientAckReceiver(channel).get_nowait()


def test_legacy_parent_poll_still_delivers_unclaimed_acks():
    route=transport();event={'kind':'ack','participant_id':'server','data':b'x'}
    route.channels['received_acks'].put(event)
    assert route.poll()==[event]


def test_actual_client_direct_acks_keep_sender_validation_and_transport_owns_cleanup():
    output=AtomicPipeQueue(128);returned=AtomicPipeQueue(32)
    client=ProcessActions(BOOTSTRAP,CaptureSender(output),ack_receiver=ClientAckReceiver(returned))
    try:
        edge=time.monotonic_ns();assert client.set_state('tracking','left',True,source_ns=edge)
        wrong_sent=[]
        def echo(sender):
            for raw in drain(output):
                action=decode_action(raw)
                ack=WireAck(action.action_type,action.action_id,action.sequence,action.robot_id,
                    action.participant_id,action.channel,True,'fixture',time.monotonic_ns(),action.stamp,(0,0))
                returned.put_nowait({'kind':'ack','participant_id':sender,'data':encode_ack(ack)})
                wrong_sent.append(action.action_id)
            client.refresh()
        until(lambda:bool(wrong_sent),lambda:echo('impostor'))
        # Wrong native-authenticated peer remains wrong at the unchanged core.
        until(lambda:client.snapshot.rejected_acks>0,lambda:echo('impostor'))
        assert client.snapshot.state('tracking','left') is None
        until(lambda:client.snapshot.state('tracking','left') is not None,lambda:echo('simulator'))
        assert client.snapshot.state('tracking','left').edge_source_ns==edge
        receipt=client.close()
        assert receipt['direct_native_ack_receiver'] is True
        assert receipt['source_exit_code']==0 and not receipt['source_forced'] and not receipt['alive']
        assert any(row.get('kind')=='ack' for row in receipt['history'])
        # Source close cannot close the transport's allocation/read channel.
        returned.put_nowait({'kind':'ack','participant_id':'simulator','data':b'after-source-close'})
    finally:
        if not client.closed:client.close()
        for channel in (output,returned):channel.cancel_join_thread();channel.close()


def test_competing_parent_ack_relay_is_explicitly_rejected():
    client=object.__new__(ProcessActions)
    client.closed=False;client._direct_native_acks=True
    class Local:
        _ack_offer_rejected=0
        def offer_ack(self,event):raise AssertionError('competing producer reached')
    client._local=Local()
    assert not client.offer_ack({'kind':'ack','data':b'x'})
    assert client._local._ack_offer_rejected==1
