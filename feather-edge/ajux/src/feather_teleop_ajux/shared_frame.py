"""A single immutable RGB/metadata snapshot shared by local simulator processes.

File locking protects metadata and pixels together. Nonblocking access skips a
busy slot instead of delaying robot execution. A restarted writer replaces its
inode so readers never mistake an old mapping for the current camera source.
"""
import fcntl
import json
import mmap
import os
import struct
import tempfile
from pathlib import Path

HEADER = struct.Struct('<8sII')
MAGIC = b'FTFRAME1'
META_LIMIT = 8192
MAX_BYTES = 4096 * 4096 * 3


class FrameWriter:
    def __init__(self, path, pixel_bytes):
        if not 0 < pixel_bytes <= MAX_BYTES:
            raise ValueError('Invalid frame capacity')
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd, temporary = tempfile.mkstemp(prefix=self.path.name, dir=self.path.parent)
        self.file = os.fdopen(fd, 'r+b')
        self.capacity = pixel_bytes
        self.file.truncate(HEADER.size + META_LIMIT + pixel_bytes)
        self.buffer = mmap.mmap(fd, 0)
        os.replace(temporary, self.path)

    def publish(self, metadata, pixels):
        packed = json.dumps(metadata, separators=(',', ':'), allow_nan=False).encode()
        view = memoryview(pixels).cast('B')
        if len(packed) > META_LIMIT or len(view) != self.capacity:
            raise ValueError('Shared frame dimensions or metadata exceed capacity')
        try:
            fcntl.flock(self.file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return False
        try:
            self.buffer[HEADER.size:HEADER.size + len(packed)] = packed
            start = HEADER.size + META_LIMIT
            self.buffer[start:start + len(view)] = view
            self.buffer[:HEADER.size] = HEADER.pack(MAGIC, len(packed), len(view))
        finally:
            fcntl.flock(self.file, fcntl.LOCK_UN)
        return True

    def close(self):
        self.buffer.close()
        self.file.close()


class FrameReader:
    def __init__(self, path):
        self.path = Path(path)
        self.file = self.buffer = self.inode = None

    def read(self, previous=None):
        stat = self.path.stat()
        identity = (stat.st_dev, stat.st_ino)
        if identity != self.inode:
            self.close()
            self.file = self.path.open('rb')
            if not HEADER.size + META_LIMIT < stat.st_size <= HEADER.size + META_LIMIT + MAX_BYTES:
                self.close()
                raise ValueError('Invalid shared frame length')
            self.buffer = mmap.mmap(self.file.fileno(), 0, access=mmap.ACCESS_READ)
            self.inode = identity
        try:
            fcntl.flock(self.file, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            return None, None
        try:
            magic, meta_size, pixel_size = HEADER.unpack(self.buffer[:HEADER.size])
            if magic != MAGIC:
                return None, None
            if not 0 < meta_size <= META_LIMIT or not 0 < pixel_size <= MAX_BYTES:
                raise ValueError('Invalid shared frame header')
            metadata = json.loads(self.buffer[HEADER.size:HEADER.size + meta_size])
            if (metadata['frame_id'], metadata['capture_time_s']) == previous:
                return None, None
            if metadata['width'] * metadata['height'] * 3 != pixel_size:
                raise ValueError('Shared pixels and metadata differ')
            start = HEADER.size + META_LIMIT
            pixels = self.buffer[start:start + pixel_size]
            if len(pixels) != pixel_size:
                raise ValueError('Truncated shared frame')
            return metadata, pixels
        finally:
            fcntl.flock(self.file, fcntl.LOCK_UN)

    def close(self):
        if self.buffer is not None:
            self.buffer.close()
        if self.file is not None:
            self.file.close()
        self.file = self.buffer = self.inode = None
