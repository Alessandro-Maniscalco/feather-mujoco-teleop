"""Single-writer append journal retained by the creating process after death.

Only a complete length-prefixed immutable record advances the atomic packed
(record count, byte offset) word. An interrupted tail is never parsed. Storage
is finite, never wraps, never waits and is unlinked only by the creator.
"""
import json
import struct

from .shared_slot import HEADER_BYTES, LatestSharedSlot


LENGTH = struct.Struct("!I")
MAX_RECORD_BYTES = 2048


class SharedJournal(LatestSharedSlot):
    def __init__(self, capacity_bytes, maximum_records, *, maximum_record_bytes=MAX_RECORD_BYTES):
        if (type(capacity_bytes) is not int or not 4096 <= capacity_bytes <= 16_777_216
                or type(maximum_records) is not int or not 1 <= maximum_records <= 32_768
                or type(maximum_record_bytes) is not int or not 128 <= maximum_record_bytes <= 8192):
            raise ValueError("bounded_shared_journal_required")
        super().__init__(capacity_bytes)
        self.maximum_records = maximum_records
        self.maximum_record_bytes = maximum_record_bytes
        self._local_commit = 0

    def __getstate__(self):
        return {**super().__getstate__(), "maximum_records":self.maximum_records,
                "maximum_record_bytes":self.maximum_record_bytes}

    def __setstate__(self, state):
        super().__setstate__(state)
        self.maximum_records = state["maximum_records"]
        self.maximum_record_bytes = state["maximum_record_bytes"]
        self._local_commit = 0

    def append(self, value):
        raw = json.dumps(value, separators=(",", ":"), allow_nan=False).encode()
        word = self._load(0)
        if word != self._local_commit:
            raise RuntimeError("journal_writer_restart_requires_new_storage")
        count, offset = word >> 32, word & 0xffffffff
        size = len(raw)+LENGTH.size
        if len(raw) > self.maximum_record_bytes or count >= self.maximum_records or offset+size > self.capacity:
            self._store(8, self._load(8)+1)
            return False
        # The tail indicator is diagnostic only. The packed commit word is
        # the sole authority for reading a complete record prefix.
        self._store(16, size)
        start = HEADER_BYTES+offset
        self._memory.buf[start:start+size] = LENGTH.pack(len(raw))+raw
        committed = ((count+1) << 32) | (offset+size)
        self._store(0, committed)
        self._local_commit = committed
        self._store(16, 0)
        return True

    def snapshot(self):
        """Read a committed prefix; callers separately establish quiescence."""
        word = self._load(0)
        count, size = word >> 32, word & 0xffffffff
        if count > self.maximum_records or size > self.capacity:
            raise ValueError("journal_commit_header")
        data = bytes(self._memory.buf[HEADER_BYTES:HEADER_BYTES+size])
        rows, offset = [], 0
        while offset < size:
            if size-offset < LENGTH.size:
                raise ValueError("journal_record_header")
            length = LENGTH.unpack_from(data, offset)[0]
            offset += LENGTH.size
            if not 0 < length <= self.maximum_record_bytes or offset+length > size:
                raise ValueError("journal_record_bounds")
            rows.append(json.loads(data[offset:offset+length]))
            offset += length
        if len(rows) != count:
            raise ValueError("journal_committed_count")
        return {"schema":"shared-append-journal-v1", "records":count, "bytes":size,
            "capacity_bytes":self.capacity, "maximum_records":self.maximum_records,
            "maximum_record_bytes":self.maximum_record_bytes,
            "dropped":self._load(8), "tail_in_progress_bytes":self._load(16),
            "commit_unchanged":word == self._load(0), "rows":rows}
