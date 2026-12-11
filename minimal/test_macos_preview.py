"""Check the native preview's complete message and process-exit boundaries."""
import multiprocessing as mp
from queue import Empty, Full
import subprocess
import sys

import pytest

from teleop_v2.atomic_queue import AtomicPipeQueue
from teleop_v2.worker_liveness import ProcessExitWatch

pytestmark = pytest.mark.skipif(sys.platform != 'darwin', reason='macOS preview backend')


def _publish(queue):
    queue.put_nowait(b'a' * 2000)
    queue.put_nowait(b'b' * 2000)
    with pytest.raises(Full):
        queue.put_nowait(b'extra')


def test_macos_queue_keeps_complete_records_after_sender_exit():
    queue = AtomicPipeQueue(2)
    process = mp.get_context('spawn').Process(target=_publish, args=(queue,))
    try:
        process.start()
        process.join(5)
        assert process.exitcode == 0
        assert queue.qsize() == 2
        assert queue.get_nowait() == b'a' * 2000
        assert queue.get_nowait() == b'b' * 2000
        assert queue.qsize() == 0
        with pytest.raises(Empty):
            queue.get_nowait()
    finally:
        if process.is_alive():
            process.kill()
            process.join(5)
        queue.close()


def test_macos_watch_retains_a_kernel_exit_notification():
    with subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(10)']) as process:
        watch = ProcessExitWatch(process.pid)
        try:
            assert not watch.dead()
            process.terminate()
            process.wait(timeout=3)
            assert watch.dead()
            assert watch.dead()
        finally:
            watch.close()
