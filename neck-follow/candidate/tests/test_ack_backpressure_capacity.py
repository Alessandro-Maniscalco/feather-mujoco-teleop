"""Actual atomic-queue retention while its ACK consumer is unavailable."""
import base64,json,time
from dataclasses import replace
from pathlib import Path
from queue import Empty,Full
import pytest
from teleop_v2.actions import decode_ack
from teleop_v2.atomic_queue import AtomicPipeQueue
from teleop_v2.loopback import control_channel_capacity

@pytest.mark.parametrize('channel',['send_acks','received_acks'])
def test_blocked_ack_consumer_retains_full_finite_budget_and_original_identity(channel):
    fixtures=json.loads((Path(__file__).resolve().parents[1]/'operator/camera/test/control-wire-fixtures.json').read_text())
    original=decode_ack(base64.b64decode(next(r['bytes_b64'] for r in fixtures if r['name']=='grab_acknowledged')))
    #31 acquisitions *12 actions +32 queued +32 owner batch +8 in-flight;
    # the remaining68 entries are finite margin, not unbounded retention.
    required=31*12+32+32+8
    capacity=control_channel_capacity(channel)
    assert required<=capacity<=1024
    queue=AtomicPipeQueue(capacity);offered=[]
    try:
        # No consumer reads until every offer succeeds or the bound rejects.
        for i in range(capacity):
            value=replace(original,action_id='retained-'+str(i),sequence=i+1)
            queue.put_nowait(value);offered.append(value)
        with pytest.raises(Full):queue.put_nowait(original)
        received=[];deadline=time.monotonic()+3
        while len(received)<capacity and time.monotonic()<deadline:
            try:received.append(queue.get_nowait())
            except Empty:time.sleep(.001)
        assert received==offered
        assert all(v.ack_time_ns==original.ack_time_ns and v.stamp==original.stamp and
            v.reference==original.reference and v.anchor==original.anchor for v in received)
        with pytest.raises(Empty):queue.get_nowait()
    finally:queue.cancel_join_thread();queue.close()

def test_ack_backlog_is_separate_from_finite_stop_fifo_and_ordinary_queues():
    for name in ('send_stop','received_stop'):assert control_channel_capacity(name)==8
    for name in ('send_actions','received_actions'):assert control_channel_capacity(name)==32
    with pytest.raises(ValueError):control_channel_capacity('pose')
