"""Small owned-process messages with enforced atomic pipe publication.

CPython 3.12 multiprocessing.Queue emits payloads <=16 KiB in one combined
header+body write. POSIX pipes publish a write <=PIPE_BUF atomically. Freeze the
object before the feeder sees it, then bound the *outer* ForkingPickler message
including its four-byte Connection header. Thus a stopped producer can leave
either no message or a complete message, never a visible partial body.

This is for trusted process-tree objects only; external bytes still require
their strict wire decoder. Large data belongs in LatestSharedSlot instead.
"""
from __future__ import annotations

import multiprocessing as mp
from multiprocessing.reduction import ForkingPickler
import os
import pickle
import sys


class AtomicMessageTooLarge(ValueError):
    pass


class AtomicPipeQueue:
    def __init__(self, maxsize):
        from .lifetime import ensure_owned_scope
        ensure_owned_scope()
        if os.name != "posix" or sys.implementation.name != "cpython" or sys.version_info[:2] != (3, 12):
            raise RuntimeError("atomic pipe adapter qualified only for POSIX CPython 3.12")
        if type(maxsize) is not int or not 1 <= maxsize <= 1024:
            raise ValueError("finite queue capacity required")
        self._queue = mp.get_context("spawn").Queue(maxsize=maxsize)
        self.pipe_buf = os.fpathconf(self._queue._writer.fileno(), "PC_PIPE_BUF")
        self.message_limit = min(self.pipe_buf, 16_384)

    def _freeze(self, value):
        frozen = bytes(ForkingPickler.dumps(value))
        # The feeder serializes this immutable bytes object, not `value`.
        framed_size = 4+len(ForkingPickler.dumps(frozen))
        if framed_size > self.message_limit:
            raise AtomicMessageTooLarge(f"atomic pipe frame {framed_size} exceeds {self.message_limit}")
        return frozen

    def put_nowait(self, value):
        self._queue.put_nowait(self._freeze(value))

    def get_nowait(self):
        return pickle.loads(self._queue.get_nowait())

    def qsize(self):
        return self._queue.qsize()

    def cancel_join_thread(self):
        self._queue.cancel_join_thread()

    def close(self):
        self._queue.close()

    def receipt(self):
        import hashlib
        import multiprocessing.connection as connection
        from pathlib import Path
        path = Path(connection.__file__)
        return {"implementation": "immutable double-pickle bounded header+body atomic pipe write",
                "pipe_buf": self.pipe_buf, "max_framed_bytes": self.message_limit,
                "python_connection_path": str(path), "python_connection_sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
