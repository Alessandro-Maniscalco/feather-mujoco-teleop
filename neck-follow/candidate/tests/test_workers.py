import ctypes
import time

from teleop_v2.workers import LatestWorker, Job


def compute_factory():
    def compute(payload):
        if payload["block_ms"]:
            # PyDLL deliberately retains the Python GIL through this native call.
            libc = ctypes.PyDLL(None)
            libc.usleep.argtypes = [ctypes.c_uint]
            libc.usleep(payload["block_ms"] * 1000)
        return payload["value"]
    return compute


def test_T09_T10_real_native_GIL_stall_isolated_and_late_result_rejected():
    left = LatestWorker(compute_factory, name="qualification-left-stall")
    right = LatestWorker(compute_factory, name="qualification-right-healthy")
    try:
        assert left.ready.wait(5) and right.ready.wait(5)
        started = time.monotonic_ns()
        assert left.submit(Job("old-grab", started+200_000_000, {"block_ms": 500, "value": "stale"}))
        assert right.submit(Job("right-current", started+200_000_000, {"block_ms": 0, "value": "fresh"}))
        ticks, right_result, left_result, expiry_at = [], None, None, None
        while time.monotonic_ns()-started < 600_000_000:
            now = time.monotonic_ns()
            ticks.append(now)
            if now-started >= 200_000_000 and expiry_at is None:
                expiry_at = now
            right_result = right.poll() or right_result
            left_result = left.poll() or left_result
            time.sleep(.005)
        assert right_result.payload == "fresh" and right_result.error is None
        assert right_result.finished_ns-started < 200_000_000
        assert left_result.payload is None and left_result.error == "expired_during_work"
        assert expiry_at-started < 230_000_000
        assert max(b-a for a, b in zip(ticks, ticks[1:])) < 30_000_000
    finally:
        left.close()
        right.close()


def test_T27_stalled_owned_worker_shutdown_is_bounded():
    worker = LatestWorker(compute_factory)
    assert worker.ready.wait(5)
    worker.submit(Job("stall", time.monotonic_ns()+10_000_000_000, {"block_ms": 1000, "value": 1}))
    time.sleep(.05)
    start = time.monotonic()
    outcome = worker.close(timeout_s=.03)
    assert time.monotonic()-start < .5
    assert outcome["forced"] and not worker.process.is_alive()


def test_paused_owned_worker_shutdown_has_no_child_lock_or_term_hang():
    import os
    import signal
    worker = LatestWorker(compute_factory)
    try:
        assert worker.ready.wait(5)
        os.kill(worker.process.pid, signal.SIGSTOP)
        started = time.monotonic()
        outcome = worker.close(timeout_s=.01)
        assert time.monotonic()-started < .5
        assert outcome["forced"] and not worker.process.is_alive()
    finally:
        if worker.process.is_alive():
            worker.process.kill()
            worker.process.join(1)


def paused_output_factory():
    """Pause this owned child after a shared-slot partial publication."""
    import os
    import signal
    from teleop_v2.shared_slot import LatestSharedSlot, HEADER_BYTES
    def partial(slot, value):
        version = slot._load(0)
        slot._store(0, version+1)
        slot._store(8, 700_000)
        slot._memory.buf[HEADER_BYTES:HEADER_BYTES+100] = b'x'*100
        os.kill(os.getpid(), signal.SIGSTOP)
        raise RuntimeError("partial writer resumed only for cleanup")
    LatestSharedSlot.put_nowait = partial
    return lambda payload: b'x'*700_000


def test_worker_poll_never_waits_for_paused_partial_large_output():
    worker = LatestWorker(paused_output_factory)
    try:
        assert worker.ready.wait(5)
        assert worker.submit(Job("large-result", time.monotonic_ns()+2_000_000_000, None))
        deadline = time.monotonic()+2
        while worker.outgoing._load(0) % 2 == 0 and time.monotonic() < deadline:
            time.sleep(.001)
        assert worker.outgoing._load(0) % 2 == 1
        started = time.monotonic()
        for _ in range(100):
            assert worker.poll() is None
        assert time.monotonic()-started < .1
    finally:
        outcome = worker.close(timeout_s=.01)
        assert outcome["forced"] and not worker.process.is_alive()
def test_repeated_snapshots_leave_no_cyclic_garbage():
    # Separate interpreter excludes pytest/plugin heap activity. With cyclic
    # collection paused, bounded temporary snapshots must be freed by refcount.
    import subprocess
    import sys
    completed = subprocess.run([sys.executable, "-c", """
import gc
from teleop_v2.workers import _snapshot
gc.collect()
gc.disable()
for _ in range(2000):
    _snapshot({'source': 1, 'values': [.1, .2, .3]})
assert gc.collect() == 0
"""],capture_output=True,text=True,timeout=10)
    assert completed.returncode == 0, completed.stderr
