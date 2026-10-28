import multiprocessing as mp
import os
from queue import Empty, Full
import signal
import time

import pytest

from teleop_v2.shared_slot import HEADER_BYTES, LatestSharedSlot


def stopped_partial_writer(slot, ready):
    slot._store(0, 1)
    slot._store(8, 1_000_000)
    slot._memory.buf[HEADER_BYTES:HEADER_BYTES+4] = b"part"
    ready.set()
    os.kill(os.getpid(), signal.SIGSTOP)


def complete_writer(slot):
    slot.put_nowait(("child", b"x"*1_000_000))
    slot.close()


def test_latest_overwrite_capacity_and_exact_payload():
    slot = LatestSharedSlot(1024)
    try:
        slot.put_nowait((1, b"original"))
        slot.put_nowait((2, b"new"))
        assert slot.overwrites == 1
        assert slot.get_nowait() == (2, b"new")
        with pytest.raises(Empty):
            slot.get_nowait()
        with pytest.raises(Full):
            slot.put_nowait(b"x"*2048)
    finally:
        slot.close()


def test_owned_sigstop_writer_mid_body_cannot_block_reader():
    context = mp.get_context("spawn")
    slot, ready = LatestSharedSlot(2_000_000), context.Event()
    child = context.Process(target=stopped_partial_writer, args=(slot, ready))
    child.start()
    try:
        assert ready.wait(5)
        started = time.monotonic_ns()
        for _ in range(100):
            with pytest.raises(Empty):
                slot.get_nowait()
        assert time.monotonic_ns()-started < 100_000_000
    finally:
        child.kill()
        child.join(3)
        slot.close()
    assert not child.is_alive()


def test_child_close_does_not_unlink_creator_storage():
    context = mp.get_context("spawn")
    slot = LatestSharedSlot(2_000_000)
    child = context.Process(target=complete_writer, args=(slot,))
    child.start()
    child.join(5)
    try:
        assert child.exitcode == 0
        assert slot.get_nowait() == ("child", b"x"*1_000_000)
        slot.put_nowait("parent remains owner")
        assert slot.get_nowait() == "parent remains owner"
    finally:
        slot.close()
