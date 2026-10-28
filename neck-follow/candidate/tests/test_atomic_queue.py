import multiprocessing as mp
import os
from queue import Empty
import signal
import time

import pytest

from teleop_v2.atomic_queue import AtomicPipeQueue, AtomicMessageTooLarge
from teleop_v2.shared_slot import SharedFlag


def stopped_atomic_writer(channel, ready, phase):
    original = channel._queue._writer._send
    def send(data):
        assert len(data) <= channel.pipe_buf
        if phase == "before":
            ready.set()
            os.kill(os.getpid(),signal.SIGSTOP)
            # SIGSTOP is asynchronous across threads. Never progress to the
            # write even if this feeder runs briefly before group-stop lands.
            while True:
                time.sleep(.01)
        original(data)
        if phase == "after":
            ready.set()
            os.kill(os.getpid(),signal.SIGSTOP)
    channel._queue._writer._send = send
    channel.put_nowait({"payload":b"x"*3000})
    while True:
        time.sleep(.01)


def test_frozen_payload_and_atomic_size_include_pickle_and_connection_header():
    channel = AtomicPipeQueue(2)
    try:
        value = {"payload":[1]}
        channel.put_nowait(value)
        value["payload"].extend(range(100_000))
        deadline=time.monotonic()+1
        while True:
            try:
                assert channel.get_nowait() == {"payload":[1]}
                break
            except Empty:
                assert time.monotonic()<deadline
                time.sleep(.001)
        with pytest.raises(AtomicMessageTooLarge):
            channel.put_nowait(b"x"*channel.pipe_buf)
        assert channel.qsize()==0
    finally:
        channel.cancel_join_thread()
        channel.close()


@pytest.mark.parametrize("phase",("before","after"))
def test_owned_sigstop_at_atomic_publication_cannot_leave_partial_visible_body(phase):
    channel,ready=AtomicPipeQueue(2),SharedFlag()
    child=mp.get_context("spawn").Process(target=stopped_atomic_writer,args=(channel,ready,phase))
    child.start()
    try:
        assert ready.wait(5)
        started=time.monotonic_ns()
        if phase == "before":
            with pytest.raises(Empty): channel.get_nowait()
        else:
            assert channel.get_nowait()=={"payload":b"x"*3000}
        assert time.monotonic_ns()-started < 100_000_000
    finally:
        child.kill()
        child.join(3)
        channel.cancel_join_thread()
        channel.close()
    assert not child.is_alive()
