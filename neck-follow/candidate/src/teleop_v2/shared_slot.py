"""One bounded latest value without feeder pipes or interprocess mutexes.

Single writer and single reader only. Native aligned uint64 atomics guard one
shared-memory slot. A reader makes one bounded copy attempt; an incomplete or
concurrent write returns Empty immediately. Producer death cannot hold a lock.
Only the creating process unlinks storage, after its owned children exit.
"""
from __future__ import annotations

import ctypes
import ctypes.util
from functools import lru_cache
from multiprocessing.shared_memory import SharedMemory
import os
import pickle
from queue import Empty, Full
import sys


HEADER_BYTES = 32  # version, payload length, reader acknowledgment, overwrite count


@lru_cache(maxsize=1)
def _atomics():
    if sys.platform == 'darwin':
        from .macos_preview import library
        native = library()
        load, store, lock_free = native.preview_atomic_load, native.preview_atomic_store, native.preview_atomic_lock_free
    else:
        library = ctypes.util.find_library("atomic")
        if not library:
            raise RuntimeError("native lock-free atomic library unavailable")
        # Tiny sequentially consistent operations retain the interpreter lock.
        native = ctypes.PyDLL(library)
        load, store, lock_free = native.__atomic_load_8, native.__atomic_store_8, native.__atomic_is_lock_free
    load.argtypes, load.restype = (ctypes.c_void_p, ctypes.c_int), ctypes.c_uint64
    store.argtypes, store.restype = (ctypes.c_void_p, ctypes.c_uint64, ctypes.c_int), None
    lock_free.argtypes, lock_free.restype = (ctypes.c_size_t, ctypes.c_void_p), ctypes.c_bool
    return native, load, store, lock_free


class LatestSharedSlot:
    def __init__(self, capacity=8_388_608):
        if type(capacity) is not int or not 1 <= capacity <= 67_108_864:
            raise ValueError("finite shared slot capacity required")
        self.capacity = capacity
        from .lifetime import shared_memory_name
        self._memory = SharedMemory(name=shared_memory_name(), create=True, size=HEADER_BYTES+capacity)
        self._owner_pid = os.getpid()
        self._closed = False
        try:
            self._initialize_atomics()
        except BaseException:
            self._memory.close()
            self._memory.unlink()
            raise
        self._memory.buf[:HEADER_BYTES] = b"\0"*HEADER_BYTES

    def _initialize_atomics(self):
        self._address = ctypes.addressof(ctypes.c_char.from_buffer(self._memory.buf))
        _, self._load_fn, self._store_fn, check = _atomics()
        if self._address % 8 or not check(8, self._address):
            raise RuntimeError("shared uint64 atomics are not natively lock-free")

    def _load(self, offset):
        return self._load_fn(self._address+offset, 5)  # sequential consistency

    def _store(self, offset, value):
        self._store_fn(self._address+offset, value, 5)

    def __getstate__(self):
        return {"name": self._memory.name, "capacity": self.capacity, "owner_pid": self._owner_pid}

    def __setstate__(self, state):
        self.capacity, self._owner_pid = state["capacity"], state["owner_pid"]
        self._memory = SharedMemory(name=state["name"])
        self._closed = False
        self._initialize_atomics()

    def put_nowait(self, value):
        if self._closed:
            raise RuntimeError("shared slot closed")
        data = pickle.dumps(value, protocol=5)
        if len(data) > self.capacity:
            raise Full("shared slot payload exceeds declared capacity")
        version = self._load(0)
        if version % 2:
            raise RuntimeError("concurrent/restarted writer requires fresh slot")
        if version >= (1 << 64)-2:
            raise RuntimeError("shared slot generation exhausted")
        if version and self._load(16) < version:
            self._store(24, self._load(24)+1)
        self._store(0, version+1)
        self._store(8, len(data))
        self._memory.buf[HEADER_BYTES:HEADER_BYTES+len(data)] = data
        self._store(0, version+2)

    def get_nowait(self):
        if self._closed:
            raise RuntimeError("shared slot closed")
        before = self._load(0)
        if before == 0 or before % 2 or before == self._load(16):
            raise Empty
        length = self._load(8)
        if not 0 < length <= self.capacity:
            raise Empty
        data = bytes(self._memory.buf[HEADER_BYTES:HEADER_BYTES+length])
        after = self._load(0)
        if before != after or after % 2:
            raise Empty
        # Pickle is only for trusted objects within this owned process tree.
        # No external wire payload is unpickled by this adapter.
        value = pickle.loads(data)
        self._store(16, after)
        return value

    def get(self, timeout=None):
        """Compatibility only for a worker; readers in control use get_nowait."""
        import time
        deadline = None if timeout is None else time.monotonic()+timeout
        while True:
            try:
                return self.get_nowait()
            except Empty:
                if deadline is not None and time.monotonic() >= deadline:
                    raise
                time.sleep(.001)

    def qsize(self):
        version = self._load(0)
        return int(version != 0 and version % 2 == 0 and version != self._load(16))

    @property
    def overwrites(self):
        """Writes replacing a value before the reader acknowledged its copy."""
        return self._load(24)

    def cancel_join_thread(self):
        pass  # There is no feeder thread.

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._memory.close()
        if os.getpid() == self._owner_pid:
            self._memory.unlink()


class SharedFlag:
    """Lock-free process flag. A stopped reader cannot block set/clear."""
    def __init__(self):
        import multiprocessing as mp
        self._value = mp.get_context("spawn").RawValue(ctypes.c_uint64, 0)
        if not _atomics()[3](8, ctypes.addressof(self._value)):
            raise RuntimeError("shared flag atomics unavailable")

    def is_set(self):
        return bool(_atomics()[1](ctypes.addressof(self._value), 5))

    def set(self):
        _atomics()[2](ctypes.addressof(self._value), 1, 5)

    def clear(self):
        _atomics()[2](ctypes.addressof(self._value), 0, 5)

    def wait(self, timeout=None):
        import time
        deadline = None if timeout is None else time.monotonic()+timeout
        while not self.is_set():
            if deadline is not None and time.monotonic() >= deadline:
                return False
            time.sleep(.001)
        return True


class AtomicValue:
    """Spawn-picklable signed int64 atomic load/store; no interprocess lock.

    Read-modify-write expressions are not atomic increments. Use one writer
    per diagnostic counter, as with the latest-slot ownership contract.
    """
    def __init__(self, value=0):
        import multiprocessing as mp
        self._value = mp.get_context("spawn").RawValue(ctypes.c_uint64, 0)
        if not _atomics()[3](8, ctypes.addressof(self._value)):
            raise RuntimeError("shared value atomics unavailable")
        self.value = value

    @property
    def value(self):
        result = _atomics()[1](ctypes.addressof(self._value), 5)
        return result if result < 1 << 63 else result-(1 << 64)

    @value.setter
    def value(self, value):
        if type(value) is not int or not -(1 << 63) <= value < 1 << 63:
            raise ValueError("signed int64 atomic value required")
        _atomics()[2](ctypes.addressof(self._value), value & ((1 << 64)-1), 5)


def backend_receipt():
    """Pin the actual host atomic library without logging environment secrets."""
    import hashlib
    from pathlib import Path
    _atomics()
    if sys.platform == 'darwin':
        from .macos_preview import library_path
        paths = {str(library_path())}
    else:
        paths = {row.split()[-1] for row in Path("/proc/self/maps").read_text().splitlines()
             if "/libatomic.so" in row}
    return {"implementation": "native lock-free aligned uint64 atomics, sequential consistency",
            "libraries": [{"path": path, "sha256": hashlib.sha256(Path(path).read_bytes()).hexdigest()}
                          for path in sorted(paths)]}
