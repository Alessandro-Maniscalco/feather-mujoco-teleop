"""Bounded event tracing. Disk writes never run in camera/control callbacks."""
import json
import os
import queue
import re
import threading
import time
import uuid
from pathlib import Path


class TimingTrace:
    def __init__(self, component, path=None, max_bytes=8*1024*1024, max_files=32):
        self.component = component
        self.epoch = uuid.uuid4().hex
        directory = path or os.getenv('TELEOP_TRACE_DIR')
        self.dropped = 0
        self.queue = queue.Queue(maxsize=8192)
        self.quit = threading.Event()
        self.thread = None
        self.max_bytes, self.max_files = max_bytes, max_files
        if directory:
            directory = Path(directory)
            directory.mkdir(parents=True, exist_ok=True)
            self.path = directory / f'{component}-{self.epoch}.jsonl'
            self.thread = threading.Thread(target=self._write, daemon=True)
            self.thread.start()

    def record(self, event, identity=0, **fields):
        if self.thread is None:
            return
        row = dict(component=self.component, epoch=self.epoch, event=event,
                   identity=identity, time_s=time.monotonic(), **fields)
        try:
            self.queue.put_nowait(row)
        except queue.Full:
            self.dropped += 1

    def _write(self):
        output = None
        part, size = 0, 0
        def open_part():
            nonlocal output, part, size
            if output is not None: output.close()
            if self.max_bytes:
                self.path = self.path.parent / f'{self.component}-{self.epoch}-{part:04d}.jsonl'
                part += 1
            output = self.path.open('x', buffering=262144)
            os.chmod(self.path, 0o600); size = 0
            if self.max_bytes:
                # Retain historical unsegmented evidence and unrelated files. Only
                # this component's known bounded trace format is eligible.
                pattern=re.compile(rf'{re.escape(self.component)}-[0-9a-f]{{32}}-[0-9]{{4,}}\.jsonl')
                old = sorted((p for p in self.path.parent.glob(f'{self.component}-*.jsonl')
                              if p != self.path and pattern.fullmatch(p.name)),key=lambda p:p.stat().st_mtime)
                for p in old[:max(0,len(old)-self.max_files+1)]: p.unlink()
        try:
            open_part()
            while not self.quit.is_set() or not self.queue.empty():
                try:
                    row = self.queue.get(timeout=.25)
                except queue.Empty:
                    output.flush()
                    continue
                line = json.dumps(row, separators=(',', ':'), allow_nan=False) + '\n'
                length = len(line.encode())
                if self.max_bytes and size and size+length>self.max_bytes: open_part()
                output.write(line); size += length
            output.write(json.dumps(dict(event='trace_end', dropped=self.dropped)) + '\n')
        finally:
            if output is not None: output.close()

    def close(self):
        self.quit.set()
        if self.thread is not None:
            self.thread.join(2)
